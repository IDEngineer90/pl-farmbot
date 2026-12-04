# locate_anything.py
# Wrapper around the nvidia/LocateAnything Hugging Face Space (ZeroGPU Gradio app).
# Sends an image + object description, gets back detections (boxes/points).
#
# There is no serverless HF Inference API for this model - it's called
# through the hosted Space's api_name="/run_inference" endpoint instead.
# The Space is ZeroGPU-quota'd per account, so a real HF access token is
# required (huggingface.co/settings/tokens), passed as HF_TOKEN env var
# or the hf_token= argument.
#
# Confirmed against the Space's app.py (run_inference_api / parse_mixed_results):
# - detections come back already parsed: [{"label", "type": "box"|"point", "coords"}]
# - coords are floats normalized to a 0-1000 grid, NOT pixel coordinates
#   - box coords = [x1, y1, x2, y2]
#   - point coords = [x, y]
#
# Requires: pip install gradio_client

import os
from gradio_client import Client, handle_file

SPACE_ID = "nvidia/LocateAnything"
API_NAME = "/run_inference"
HF_TOKEN_ENV = "HF_TOKEN"

_client = None


def _get_client(hf_token=None):
    global _client
    if _client is None:
        token = hf_token or os.environ.get(HF_TOKEN_ENV)
        if not token:
            raise RuntimeError(
                f"No HF access token: set {HF_TOKEN_ENV} or pass hf_token= "
                "(get one at huggingface.co/settings/tokens)"
            )
        _client = Client(SPACE_ID, token=token)
    return _client


def locate(image_path, category, task_type="Detection", model_mode="hybrid", hf_token=None):
    """
    Send an image + comma-separated object description(s) to LocateAnything.
    Returns the metadata dict: {"success", "detections", "raw_text", "stats", ...}
    (coords in "detections" are normalized 0-1000, not pixels - see to_pixels()).
    Raises RuntimeError if the call fails or the model reports an error.
    """
    client = _get_client(hf_token)
    _, _, meta = client.predict(
        input_type="Image",
        image_file=handle_file(image_path),
        video_file=None,
        task_type=task_type,
        category=category,
        model_mode=model_mode,
        temp=0.7,
        top_p=0.9,
        top_k=20,
        short_size=None,
        question_override=None,
        max_video_frames=4,
        api_name=API_NAME,
    )
    if not meta.get("success"):
        raise RuntimeError(f"LocateAnything failed: {meta.get('error')}")
    return meta


def to_pixels(coords, img_width, img_height):
    """Rescale normalized 0-1000 coords ([x1,y1,x2,y2] or [x,y]) to pixel coordinates."""
    return [
        c / 1000.0 * (img_width if i % 2 == 0 else img_height)
        for i, c in enumerate(coords)
    ]
