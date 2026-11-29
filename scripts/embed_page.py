"""Refresh the page source embedded in the ESP firmware before each build."""

from pathlib import Path

Import("env")

project_root = Path(env.subst("$PROJECT_DIR"))
template = (project_root / "src/controlServer/page_assets.cpp.in").read_text(encoding="utf-8")
page_files = {
    "PAGE_HTML": project_root / "data/page.html",
    "PAGE_JS": project_root / "src/controlServer/page.js",
    "PAGE_CSS": project_root / "data/page.css",
}

generated = template
for name, path in page_files.items():
    generated = generated.replace(f"@{name}@", path.read_text(encoding="utf-8"))

output = project_root / ".pio/generated/page_assets.cpp"
output.parent.mkdir(parents=True, exist_ok=True)
if not output.exists() or output.read_text(encoding="utf-8") != generated:
    output.write_text(generated, encoding="utf-8")
