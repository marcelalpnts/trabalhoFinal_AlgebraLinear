"""Remove apenas caches e resultados locais conhecidos de ferramentas de teste."""
from pathlib import Path
import os
import shutil

ROOT = Path(__file__).resolve().parents[1]
SKIP_DIRS = {".git", "venv", ".venv", "node_modules"}
CACHE_DIRS = {"__pycache__", ".pytest_cache", "htmlcov"}
CACHE_FILES = {".coverage"}
removed = []

for current, dirs, files in os.walk(ROOT):
    dirs[:] = [name for name in dirs if name not in SKIP_DIRS]
    for name in list(dirs):
        if name in CACHE_DIRS:
            path = Path(current) / name
            removed.append(str(path.relative_to(ROOT)))
            shutil.rmtree(path)
            dirs.remove(name)
    for name in files:
        if name in CACHE_FILES or name.endswith((".pyc", ".pyo", ".tmp")):
            path = Path(current) / name
            path.unlink()
            removed.append(str(path.relative_to(ROOT)))

print("Caches removidos:" if removed else "Nenhum cache para remover.")
for path in removed:
    print(f"  {path}")
