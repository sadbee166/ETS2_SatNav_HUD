"""Build the SatNav ribbon model package using the MIT-licensed base geometry.

The native renderer places the model at the center of each one-meter segment.
The translucent green material and wider navigation strip are specific to this mod.
"""
from pathlib import Path
import sys
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "third_party/BackingLanePrediction/tools"))
from make_assets import make_dds, make_tobj, make_material, make_pmd, make_pmg

output = ROOT / "build/ets2_satnav.scs"
output.parent.mkdir(exist_ok=True)
model = "/model/rto_guides/line_blue"
rgb = (83, 220, 151)
files = {
    model + ".dds": make_dds(rgb, 176),
    model + ".tobj": make_tobj(model + ".dds"),
    model + ".mat": make_material(rgb, model + ".tobj", (1.6, 180.0), "eut2.dif.lum.over"),
    model + ".pmd": make_pmd(model + ".mat"),
    model + ".pmg": make_pmg(0.4, 0.5, 0.72),
    "/manifest.sii": b'SiiNunit\n{\nmod_package : .satnav {\n package_version: "0.1"\n display_name: "ETS2 SatNav Driving Trace"\n author: "ETS2 SatNav HUD"\n category[]: "interior"\n description_file: "description.txt"\n}\n}\n',
    "/description.txt": b'In-world SatNav navigation ribbon. Requires the ETS2 SatNav plugin.\nModel geometry derived from the MIT-licensed Reverse Posture Assistant and Backing & Lane Prediction projects.\n',
}
with ZipFile(output, "w", ZIP_DEFLATED) as archive:
    for name, contents in files.items():
        archive.writestr(name.lstrip("/"), contents)
print(output)
