# locate_anything_run.py
# Single-file, standalone test script for the nvidia/LocateAnything HF Space.
# Run this directly in VS Code (Run Python File) - no other project files needed.
#
# What it does:
#   1. Sends IMAGE_PATH + CATEGORY to the hosted Space via gradio_client.
#   2. Prints the raw detections (normalized 0-1000 coords).
#   3. Draws the boxes/points on the image (rescaled to real pixels) and
#      saves them next to the input image so you can open it and check.
#
# Setup steps (Windows / VS Code) are at the bottom of this file.

import os
from gradio_client import Client, handle_file
from PIL import Image, ImageDraw

# ================= CONFIG - edit these =================
#C:\Users\irakl\Pictures\Screenshots
IMAGE_PATH = r"C:\Users\irakl\Pictures\Screenshots\Seedling.png"
#IMAGE_PATH = r"C:\Users\irakl\Desktop\Seedling.png"
CATEGORY = "stem"       # comma-separated objects to find
TASK_TYPE = "Pointing" # "Detection"
HF_TOKEN = os.environ.get("HF_TOKEN", "")  # never hardcode this - this file is public on GitHub

SPACE_ID = "nvidia/LocateAnything"
API_NAME = "/run_inference"


def to_pixels(coords, img_width, img_height):
    """Rescale normalized 0-1000 coords ([x1,y1,x2,y2] or [x,y]) to pixel coordinates."""
    return [
        c / 1000.0 * (img_width if i % 2 == 0 else img_height)
        for i, c in enumerate(coords)
    ]


def main():
    if not HF_TOKEN:
        raise RuntimeError(
            "No HF access token. Set HF_TOKEN env var or hardcode HF_TOKEN in this file. "
            "Get one at https://huggingface.co/settings/tokens"
        )
    if not os.path.exists(IMAGE_PATH):
        raise RuntimeError(f"IMAGE_PATH does not exist: {IMAGE_PATH}")

    print(f"Calling {SPACE_ID} ...")
    client = Client(SPACE_ID, token=HF_TOKEN)
    _, _, meta = client.predict(
        input_type="Image",
        image_file=handle_file(IMAGE_PATH),
        video_file=None,
        task_type=TASK_TYPE,
        category=CATEGORY,
        model_mode="hybrid",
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

    detections = meta.get("detections", [])
    print(f"\nraw_text:\n{meta.get('raw_text')}\n")
    print(f"{len(detections)} detection(s):")
    for det in detections:
        print(f"  {det['label']} ({det['type']}): {det['coords']}")

    # Draw boxes/points in real pixel coordinates and save alongside the input image
    img = Image.open(IMAGE_PATH).convert("RGB")
    draw = ImageDraw.Draw(img)
    for det in detections:
        px = to_pixels(det["coords"], img.width, img.height)
        if det["type"] == "box":
            x1, y1, x2, y2 = px
            draw.rectangle([x1, y1, x2, y2], outline="red", width=3)
            draw.text((x1 + 2, y1 + 2), det["label"], fill="red")
        elif det["type"] == "point":
            x, y = px
            r = 6
            draw.ellipse([x - r, y - r, x + r, y + r], outline="red", width=3)
            draw.text((x + r + 2, y), det["label"], fill="red")

    out_path = os.path.splitext(IMAGE_PATH)[0] + "_detected.png"
    img.save(out_path)
    print(f"\nSaved annotated image: {out_path}")
    img.show()


if __name__ == "__main__":
    main()


# ================= Windows / VS Code setup =================
#
# 1. Install Python 3.9+ if you don't have it (python.org), and the VS Code
#    "Python" extension (Microsoft) if not already installed.
#
# 2. Open this project folder in VS Code, then open a terminal in VS Code
#    (Terminal > New Terminal - it opens PowerShell on Windows).
#
# 3. Create and activate a virtual environment (recommended, keeps this
#    isolated from other Python installs):
#       py -3 -m venv .venv
#       .\.venv\Scripts\Activate.ps1
#    If PowerShell blocks the activation script with an execution-policy
#    error, run this once (per-user, safe):
#       Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
#
#    In VS Code, select this venv as the interpreter:
#       Ctrl+Shift+P -> "Python: Select Interpreter" -> .venv
#
# 4. Install dependencies:
#       pip install gradio_client Pillow
#
# 5. Get a Hugging Face access token:
#       - Sign in at https://huggingface.co
#       - https://huggingface.co/settings/tokens -> "New token" -> role "Read" is enough
#       - Copy the token (starts with "hf_")
#
# 6. Set it as an environment variable so you don't hardcode it in the file:
#       For just this terminal session:
#           $env:HF_TOKEN = "hf_xxxxxxxxxxxxxxxxxxxx"
#       Persisted across future terminals/reboots:
#           setx HF_TOKEN "hf_xxxxxxxxxxxxxxxxxxxx"
#       (setx requires a NEW terminal window to take effect)
#
# 7. Edit IMAGE_PATH and CATEGORY above, then run:
#       python locate_anything_run.py
#    or just press the Run button / F5 in VS Code with this file open.
