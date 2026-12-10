#!/usr/bin/env bash
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PORT="${1:-8080}"

echo "=================================================================="
echo " Apresentação 3D — Álgebra Linear (Tema 14: Robótica)"
echo " Servindo localmente (100% offline) a partir de:"
echo "   $DIR"
echo ""
echo " Abra no navegador:  http://localhost:${PORT}"
echo " Backup em PDF:      http://localhost:${PORT}/?print-pdf"
echo " Pressione Ctrl+C para encerrar o servidor."
echo "=================================================================="

cd "$DIR"
exec python3 -m http.server "$PORT" --bind 127.0.0.1
