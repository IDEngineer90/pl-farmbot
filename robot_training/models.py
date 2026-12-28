"""Local low-rank adaptation for structured next-tool prediction. No tool execution."""

import json
from pathlib import Path
import shutil
import time

from . import dataset, store


def read_examples(path, group):
    examples = path / ("language-" + group + ".jsonl")
    if not examples.exists():
        raise ValueError("need reviewed language examples in " + group)
    with examples.open(encoding="utf8") as f:
        for line in f:
            row = json.loads(line)
            user, assistant = row["messages"]
            yield user["content"], assistant["content"]


def prompt(text):
    return (
        "Return JSON with tool and arguments for this FarmBot request.\n" + text + "\nResponse:\n"
    )


def fingerprint(path):
    base = Path(path).resolve(strict=True)
    if not base.is_dir() or not list(base.glob("*.safetensors")):
        raise ValueError("use a local Hugging Face causal LM with safetensors")
    return store.digest(
        store.encode(
            {
                f.name: dataset.sha(f)
                for f in sorted(base.iterdir())
                if f.is_file() and f.suffix in (".json", ".safetensors", ".model", ".txt")
            }
        ).encode()
    )


def load_base(path):
    import torch
    from transformers import AutoModelForCausalLM, AutoTokenizer

    # Training is intentionally local. No remote code or pickle checkpoints.
    tokenizer = AutoTokenizer.from_pretrained(path, local_files_only=True, trust_remote_code=False)
    if tokenizer.eos_token_id is None:
        raise ValueError("missing EOS token")
    device = "cuda" if torch.cuda.is_available() else "cpu"
    dtype = torch.bfloat16 if device == "cuda" and torch.cuda.is_bf16_supported() else torch.float32
    model = AutoModelForCausalLM.from_pretrained(
        path, local_files_only=True, trust_remote_code=False, use_safetensors=True, dtype=dtype
    ).to(device)
    return model, tokenizer


def tokens(tok, text):
    ids = tok.encode(prompt(text), add_special_tokens=False)
    return ([tok.bos_token_id] if tok.bos_token_id is not None else []) + ids


def train(root, version, base, epochs=1):
    import torch
    from peft import LoraConfig, get_peft_model

    if not 1 <= epochs <= 20:
        raise ValueError("epochs outside 1-20")
    path = dataset.verify(root, version)
    next(read_examples(path, "test"))
    next(read_examples(path, "train"))
    signature = fingerprint(base)
    torch.manual_seed(42)
    raw, tok = load_base(base)
    model = get_peft_model(
        raw,
        LoraConfig(
            task_type="CAUSAL_LM",
            r=8,
            lora_alpha=16,
            target_modules="all-linear",
            lora_dropout=0.05,
        ),
    )
    model.train()
    optimizer = torch.optim.AdamW([p for p in model.parameters() if p.requires_grad], lr=1e-4)
    steps = 0
    for _ in range(epochs):
        for text, answer in read_examples(path, "train"):
            prefix = tokens(tok, text)
            target = tok.encode(answer, add_special_tokens=False) + [tok.eos_token_id]
            if len(target) > 128 or len(prefix) + 128 > min(
                2048, getattr(raw.config, "max_position_embeddings", 2048)
            ):
                raise ValueError("example exceeds model or response window")
            inputs = torch.tensor([prefix + target], device=model.device)
            labels = torch.tensor([[-100] * len(prefix) + target], device=model.device)
            optimizer.zero_grad(set_to_none=True)
            loss = model(input_ids=inputs, labels=labels, use_cache=False).loss
            if not torch.isfinite(loss):
                raise ValueError("non-finite loss")
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0, error_if_nonfinite=True)
            optimizer.step()
            steps += 1
    key = store.uid()
    dest = root / "models" / key
    dest.mkdir(mode=0o700, parents=True)
    try:
        model.save_pretrained(dest, safe_serialization=True)
        report = dict(
            model=key,
            dataset=version,
            steps=steps,
            last_loss=loss.item(),
            base_sha256=signature,
            epochs=epochs,
            seed=42,
        )
        (dest / "training.json").write_text(store.encode(report), encoding="utf8")
        checksum = store.digest(store.encode(dataset.file_hashes(dest)).encode())
        with store.db(root, True) as con:
            con.execute(
                "INSERT INTO model_versions VALUES(?,?,?,?,?)",
                (key, version, "lora", checksum, time.time()),
            )
        return report
    except BaseException:
        shutil.rmtree(dest)
        raise


def artifact(root, model):
    path = root / "models" / store.identifier(model)
    with store.db(root) as con:
        row = con.execute("SELECT * FROM model_versions WHERE id=?", (model,)).fetchone()
    if not row or row["digest"] != store.digest(store.encode(dataset.file_hashes(path)).encode()):
        raise ValueError("missing or altered adapter")
    return path, json.loads((path / "training.json").read_text(encoding="utf8"))


def score(examples, predict):
    n = valid = correct = exact = 0
    for text, answer in examples:
        n += 1
        target = json.loads(answer)
        output = predict(text)
        try:
            obj = dataset.checked_target(json.loads(output))
        except (TypeError, ValueError, KeyError):
            continue
        valid += 1
        correct += obj["tool"] == target["tool"]
        exact += store.encode(obj) == store.encode(target)
    if not n:
        raise ValueError("empty evaluation set")
    return dict(n=n, valid=valid, tool_correct=correct, exact=exact, exact_rate=exact / n)


def evaluate(root, key, base):
    import torch
    from peft import PeftModel

    path, config = artifact(root, key)
    if fingerprint(base) != config["base_sha256"]:
        raise ValueError("wrong base model")
    version = config["dataset"]
    data = dataset.verify(root, version)
    raw, tok = load_base(base)
    model = PeftModel.from_pretrained(raw, path, local_files_only=True).eval()

    @torch.inference_mode()
    def predict(text):
        ids = torch.tensor([tokens(tok, text)], device=model.device)
        if ids.shape[1] + 128 > min(2048, getattr(raw.config, "max_position_embeddings", 2048)):
            raise ValueError("evaluation prompt exceeds context")
        out = model.generate(
            input_ids=ids,
            attention_mask=torch.ones_like(ids),
            max_new_tokens=128,
            do_sample=False,
            num_beams=1,
            pad_token_id=tok.eos_token_id,
        )
        return tok.decode(out[0, ids.shape[1] :], skip_special_tokens=True)

    with model.disable_adapter():
        baseline = score(read_examples(data, "test"), predict)
    metrics = {"base": baseline, "candidate": score(read_examples(data, "test"), predict)}
    with store.db(root, True) as con:
        con.execute(
            "INSERT OR REPLACE INTO evaluation_results VALUES(?,?,?,?)",
            (key, version, time.time(), store.encode(metrics)),
        )
    return metrics


def compare(root, version):
    with store.db(root) as con:
        return {
            r[0]: json.loads(r[1])
            for r in con.execute(
                "SELECT model,metrics FROM evaluation_results WHERE dataset=?",
                (store.identifier(version),),
            )
        }


def selected(con):
    row = con.execute("SELECT * FROM releases ORDER BY id DESC LIMIT 1").fetchone()
    return dict(row) if row else {}


def release(root, key, evidence, rollback=False):
    """Local registry only. Null means base model. No deployment side effects."""
    if not evidence.strip():
        raise ValueError("operator review evidence required")
    with store.db(root, True) as con:
        latest = selected(con)
        if rollback:
            if not latest:
                raise ValueError("no selection to roll back")
            key = latest["previous"]
        if key:
            _, meta = artifact(root, key)
            dataset.verify(root, meta["dataset"])
            results = compare(root, meta["dataset"]).get(key)
            if not results:
                raise ValueError("evaluation required")
            if not rollback:
                a, b = results["candidate"], results["base"]
                if (
                    a["exact"] <= b["exact"]
                    or a["tool_correct"] < b["tool_correct"]
                    or a["valid"] < b["valid"]
                ):
                    raise ValueError("no verified improvement over base on this dataset")
        elif not rollback:
            raise ValueError("select a model ID")
        if latest.get("model") == key:
            raise ValueError("unchanged selection")
        con.execute(
            "INSERT INTO releases(ts,model,previous,evidence) VALUES(?,?,?,?)",
            (time.time(), key, latest.get("model"), evidence),
        )
        return selected(con)
