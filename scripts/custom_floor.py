"""Replace the Duckiematrix ground grass with a floor photo (web renderer data file).

Runs inside the duckiematrix image (see scripts/custom_floor.sh). The photo repeats
across the whole ground; one copy covers WIDTH_M x HEIGHT_M. The grass material is
kept (the bottom range sensor reads it cleanly), only its texture, tint, bump and
parallax change.
"""
import sys

import cv2
import numpy as np
import UnityPy
from PIL import Image

src, photo, width_m, height_m, out = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), sys.argv[5]

# The sim lighting washes a bright photo out: move the floor colour to neutral grey and add contrast.
img = cv2.imread(photo)
bg = np.median(img.reshape(-1, 3), axis=0).astype(np.float32)
h = max(256, round(2048 * img.shape[0] / img.shape[1] / 256) * 256)
img = cv2.resize(img, (2048, h), interpolation=cv2.INTER_AREA).astype(np.float32)
img = np.clip((img - bg) * 1.8 + 150.0, 0, 255).astype(np.uint8)
hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
hsv[..., 1] = np.clip(hsv[..., 1].astype(np.float32) * 1.5, 0, 255).astype(np.uint8)
pil = Image.fromarray(cv2.cvtColor(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR), cv2.COLOR_BGR2RGB))

env = UnityPy.load(src)
done = []
for obj in env.objects:
    if obj.type.name == "Texture2D" and obj.peek_name() == "groundgrass01":
        d = obj.read()
        d.image = pil
        d.m_TextureSettings.m_FilterMode = 1
        d.m_TextureSettings.m_Aniso = 8
        d.save()
        done.append("texture")
    elif obj.type.name == "Material" and obj.peek_name() in ("GrassMaterial", "GrassMaterialQuarters"):
        d = obj.read_typetree()
        props = d["m_SavedProperties"]
        span = 100.0 if d["m_Name"] == "GrassMaterial" else 25.0  # metres covered by one texture repeat set
        for name, t in props["m_TexEnvs"]:
            if name in ("_BaseMap", "_MainTex"):
                t["m_Scale"] = {"x": span / width_m, "y": span / height_m}
        props["m_Colors"] = [(n, {"r": 1.0, "g": 1.0, "b": 1.0, "a": 1.0}) if n in ("_BaseColor", "_Color") else (n, v)
                             for n, v in props["m_Colors"]]
        props["m_Floats"] = [(n, 0.0) if n in ("_BumpScale", "_Parallax") else (n, v) for n, v in props["m_Floats"]]
        if isinstance(d.get("m_ValidKeywords"), list):
            d["m_ValidKeywords"] = [k for k in d["m_ValidKeywords"] if k != "_PARALLAXMAP"]
        obj.save_typetree(d)
        done.append(d["m_Name"])
assert len(done) == 3, f"expected texture + 2 grass materials, patched {done}"

# Save the inner bundle with lz4 first, otherwise the file grows from ~115 MB to ~290 MB.
bundle = env.file.files["data.unity3d"]
packed = bundle.save(packer="lz4")
bundle.save = lambda *a, **k: packed
data = env.file.save()
open(out, "wb").write(data)
print(f"wrote {out} ({len(data) // 1_000_000} MB)")
