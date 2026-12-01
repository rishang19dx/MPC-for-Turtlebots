"""Emit Google Slides batchUpdate requests that recreate chosen slides of the generated .pptx.

Used to add slides to the live Google Slides copy without re-uploading the whole deck
(which would create a second file). Images are mapped to Drive URLs by file name.

  python3 presentation/pptx_to_slides.py <slide_no> <insertion_index> <id_prefix> > requests.json
"""
import hashlib
import json
import os
import sys

from pptx import Presentation
from pptx.enum.shapes import MSO_AUTO_SHAPE_TYPE, MSO_SHAPE_TYPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
EMU = 12700.0
INSET_X, INSET_Y = 7.2, 3.6          # Google Slides' default text-box padding (pt)
DRIVE = {  # asset file name -> Drive file id (link-shared slide-assets folder)
    "gazebo_obstacles.png": "1kUIke9Nf4iTLlIvi3C190h06aCdhHNAt",
    "ext_adaptation.png": "1k884iyiA_bc69QjRma9Cl5INTlZolUmj",
    "ext_dynamic.png": "1C5hn9AwSe9wAf_Kv_tE6RPxroSmlJCwn",
    "ext_pathfollow.png": "1YAwn-LmTMWAZPkD699Wk4MrABgeh9s1Y",
    "ext_solvers.png": "13J9tjxPRr_fhVlDTunE__vUHunc_gPWl",
    "realtime.png": "1yt1GNm4iV-12ws1CH0JvE4mkweWes50V",
    "arch_tb4.png": "1BIwMY6RIBiK_3YAMhGREYKcjpcfhMfs8",
    "logo_gazebo.png": "1k1m5c8wuCiqIGqQBk-kjRn7cIAObjWvT",
    "hardware_robot1_paths.png": "1ttogEoHd7SESE2vME8kGESkJjtMdsyLR",
}


def _blob_index():
    idx = {}
    for name in DRIVE:
        p = os.path.join(HERE, "assets", name)
        idx[hashlib.sha1(open(p, "rb").read()).hexdigest()] = name
    return idx


def rgb(c):
    return {"red": c[0] / 255, "green": c[1] / 255, "blue": c[2] / 255}


def props(page, x, y, w, h):
    return {"pageObjectId": page, "size": {"width": {"magnitude": round(w, 2), "unit": "PT"},
                                           "height": {"magnitude": round(h, 2), "unit": "PT"}},
            "transform": {"scaleX": 1, "scaleY": 1, "translateX": round(x, 2), "translateY": round(y, 2), "unit": "PT"}}


def text_requests(oid, tf):
    reqs, text, runs, paras = [], "", [], []
    for i, p in enumerate(tf.paragraphs):
        start = len(text)
        for r in p.runs:
            s = len(text)
            text += r.text
            f = r.font
            st = {"fontFamily": f.name, "fontSize": {"magnitude": f.size.pt, "unit": "PT"},
                  "bold": bool(f.bold), "italic": bool(f.italic)}
            if f.color and f.color.type is not None:
                st["foregroundColor"] = {"opaqueColor": {"rgbColor": rgb(f.color.rgb)}}
            runs.append((s, len(text), st))
        paras.append((start, len(text), p))
        if i < len(tf.paragraphs) - 1:
            text += "\n"
    if not text:
        return reqs
    reqs.append({"insertText": {"objectId": oid, "text": text}})
    for s, e, st in runs:
        if e > s:
            reqs.append({"updateTextStyle": {"objectId": oid, "textRange": {"type": "FIXED_RANGE", "startIndex": s,
                         "endIndex": e}, "style": st,
                         "fields": "fontFamily,fontSize,bold,italic" + (",foregroundColor" if "foregroundColor" in st else "")}})
    for s, e, p in paras:
        al = {PP_ALIGN.CENTER: "CENTER", PP_ALIGN.RIGHT: "END"}.get(p.alignment, "START")
        ps = {"alignment": al, "lineSpacing": round(100 * (p.line_spacing or 1.0)),
              "spaceBelow": {"magnitude": p.space_after.pt if p.space_after is not None else 0, "unit": "PT"}}
        reqs.append({"updateParagraphStyle": {"objectId": oid, "textRange": {"type": "FIXED_RANGE", "startIndex": s,
                     "endIndex": e + (1 if e < len(text) else 0)}, "style": ps,
                     "fields": "alignment,lineSpacing,spaceBelow"}})
    return reqs


def slide_requests(slide, page, index, prefix):
    blobs = _blob_index()
    R = [{"createSlide": {"objectId": page, "insertionIndex": index, "slideLayoutReference": {"predefinedLayout": "BLANK"}}}]
    for n, sh in enumerate(slide.shapes):
        oid = f"{prefix}_{n}"
        x, y, w, h = sh.left / EMU, sh.top / EMU, sh.width / EMU, sh.height / EMU
        if sh.shape_type == MSO_SHAPE_TYPE.PICTURE:
            name = blobs.get(hashlib.sha1(sh.image.blob).hexdigest())
            if name is None:
                raise SystemExit(f"image on slide not in DRIVE map (shape {n})")
            R.append({"createImage": {"objectId": oid, "url": f"https://drive.google.com/uc?export=view&id={DRIVE[name]}",
                                      "elementProperties": props(page, x, y, w, h)}})
            continue
        is_text = sh.shape_type == MSO_SHAPE_TYPE.TEXT_BOX
        if is_text:
            R.append({"createShape": {"objectId": oid, "shapeType": "TEXT_BOX",
                                      "elementProperties": props(page, x - INSET_X, y - INSET_Y, w + 2 * INSET_X, h + 2 * INSET_Y)}})
        else:
            kind = {MSO_AUTO_SHAPE_TYPE.ROUNDED_RECTANGLE: "ROUND_RECTANGLE", MSO_AUTO_SHAPE_TYPE.OVAL: "ELLIPSE"}.get(
                sh.auto_shape_type, "RECTANGLE")
            R.append({"createShape": {"objectId": oid, "shapeType": kind, "elementProperties": props(page, x, y, w, h)}})
            sp = {"shapeBackgroundFill": {"solidFill": {"color": {"rgbColor": rgb(sh.fill.fore_color.rgb)}}}
                  if sh.fill.type == 1 else {"propertyState": "NOT_RENDERED"}}
            if sh.line.fill.type == 1:
                sp["outline"] = {"outlineFill": {"solidFill": {"color": {"rgbColor": rgb(sh.line.color.rgb)}}},
                                 "weight": {"magnitude": sh.line.width.pt, "unit": "PT"}}
            else:
                sp["outline"] = {"propertyState": "NOT_RENDERED"}
            R.append({"updateShapeProperties": {"objectId": oid, "shapeProperties": sp,
                                                "fields": "shapeBackgroundFill,outline"}})
        if sh.has_text_frame and sh.text_frame.text:
            R += text_requests(oid, sh.text_frame)
            if sh.text_frame.vertical_anchor == MSO_ANCHOR.MIDDLE:
                R.append({"updateShapeProperties": {"objectId": oid, "shapeProperties": {"contentAlignment": "MIDDLE"},
                                                    "fields": "contentAlignment"}})
    return R


def main():
    no, index, prefix = int(sys.argv[1]), int(sys.argv[2]), sys.argv[3]
    prs = Presentation(os.path.join(HERE, "nmpc_presentation.pptx"))
    slide = prs.slides[no - 1]
    reqs = slide_requests(slide, prefix, index, prefix)
    print(json.dumps(reqs, separators=(",", ":"), ensure_ascii=False))
    notes = slide.notes_slide.notes_text_frame.text if slide.has_notes_slide else ""
    with open(os.path.join(HERE, "preview", f"{prefix}_notes.txt"), "w") as f:
        f.write(notes)


if __name__ == "__main__":
    main()
