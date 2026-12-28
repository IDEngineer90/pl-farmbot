"""Local Moondream 3.1 segmentation HTTP adapter; run on the GPU laptop.
Only bind to loopback or a trusted private network. No motor access.
"""
import argparse
import base64
import io
import json
import re
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

def box_values(box):
    b = np.array([box[k] for k in ("x_min","y_min","x_max","y_max")],dtype=float)
    if not np.isfinite(b).all() or not (0 <= b[0] < b[2] <= 1 and 0 <= b[1] < b[3] <= 1):
        raise ValueError("invalid normalized bounding box")
    return b

def mask_pixels(segment, size, limit=384):
    import cairosvg
    from PIL import Image, ImageFilter
    x,y,X,Y = box_values(segment["bbox"])
    path = segment["path"]
    # Restrict to SVG path syntax, never interpolate XML or URLs.
    if not isinstance(path,str) or not 1 <= len(path) <= 100000 or not re.fullmatch(r"[MmZzLlHhVvCcSsQqTtAa0-9eE.,+\-\s]+",path):
        raise ValueError("invalid SVG path")
    w,h = size
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1 1" preserveAspectRatio="none">'
           f'<path d="{path}" transform="translate({x} {y}) scale({X-x} {Y-y})" fill="white"/></svg>')
    png = cairosvg.svg2png(bytestring=svg.encode(),output_width=w,output_height=h)
    mask = Image.open(io.BytesIO(png)).convert("RGBA").getchannel("A")
    # Erode edges to reduce mixed foreground/background depth.
    mask = np.asarray(mask.filter(ImageFilter.MinFilter(3)))
    yy,xx = np.where(mask >= 250)
    if len(xx) < 24: raise ValueError("segmentation too small")
    # Uniform deterministic sample of row-major foreground coordinates.
    idx = np.linspace(0,len(xx)-1,min(limit,len(xx)),dtype=int)
    return np.column_stack((xx[idx],yy[idx])).tolist()

def detect(model, image, label):
    boxes = model.detect(image,label)["objects"]
    if not isinstance(boxes,list) or len(boxes)!=1:
        raise ValueError("expected exactly one target; specify a unique object")
    b = box_values(boxes[0])
    segment = model.segment(image,label,spatial_refs=[b.tolist()])
    s = box_values(segment["bbox"])
    ix = max(0,min(b[2],s[2])-max(b[0],s[0]))
    iy = max(0,min(b[3],s[3])-max(b[1],s[1]))
    union = (b[2]-b[0])*(b[3]-b[1])+(s[2]-s[0])*(s[3]-s[1])-ix*iy
    if ix*iy/union < .5: raise ValueError("detection/segmentation disagree")
    return {"pixels":mask_pixels(segment,image.size),"bbox":segment["bbox"],"object":label}

def main():
    from PIL import Image
    import moondream as md
    parser=argparse.ArgumentParser()
    parser.add_argument("--host",default="127.0.0.1")
    parser.add_argument("--port",type=int,default=8770)
    parser.add_argument("--model",default="moondream3.1-9B-A2B")
    args=parser.parse_args()
    model=md.photon(args.model)
    lock=threading.Lock()
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            try:
                if self.path!="/object_pixels": raise ValueError("unknown endpoint")
                n=int(self.headers.get("Content-Length","0"))
                if not 1<=n<=8_000_000: raise ValueError("invalid request size")
                data=json.loads(self.rfile.read(n))
                label=data["object"]
                if not isinstance(label,str) or not 1<=len(label.strip())<=150: raise ValueError("invalid object")
                raw=base64.b64decode(data["image_base64"],validate=True)
                with Image.open(io.BytesIO(raw)) as src:
                    if src.width*src.height>4_000_000: raise ValueError("image too large")
                    image=src.convert("RGB")
                with lock: result=detect(model,image,label)
                status=200
            except Exception as exc:
                status=400
                result={"error":str(exc)}
            body=json.dumps(result).encode()
            self.send_response(status)
            self.send_header("Content-Type","application/json")
            self.send_header("Content-Length",str(len(body)))
            self.end_headers()
            self.wfile.write(body)
    ThreadingHTTPServer((args.host,args.port),Handler).serve_forever()

if __name__=="__main__": main()
