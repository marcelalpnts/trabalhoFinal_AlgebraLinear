.DEFAULT_GOAL := help

ifeq ($(OS),Windows_NT)
VENV_PYTHON ?= venv/Scripts/python.exe
PYTHON_BOOTSTRAP ?= py
PYTHON_BOOTSTRAP_ARGS ?= -3
else
VENV_PYTHON ?= venv/bin/python
PYTHON_BOOTSTRAP ?= python3
PYTHON_BOOTSTRAP_ARGS ?=
endif

PYTHON ?= $(VENV_PYTHON)
PYTHON_CLEAN ?= $(PYTHON)
PORT ?= 8080
BROWSER ?= google-chrome

COLOR_CYAN := $(shell if [ -t 1 ] && [ -z "$$NO_COLOR" ] && [ "$$TERM" != dumb ]; then printf '\033[36m'; fi)
COLOR_GREEN := $(shell if [ -t 1 ] && [ -z "$$NO_COLOR" ] && [ "$$TERM" != dumb ]; then printf '\033[32m'; fi)
COLOR_RESET := $(shell if [ -t 1 ] && [ -z "$$NO_COLOR" ] && [ "$$TERM" != dumb ]; then printf '\033[0m'; fi)

.PHONY: help setup install run slides test test-python test-javascript validate check clean

help:
	@printf '%s\n' 'Álgebra Linear aplicada à Robótica — comandos disponíveis'
	@printf '%s\n' 'Uso: make <alvo> [PYTHON=... PORT=... BROWSER=...]'
	@printf '  %s%-18s%s %s\n' '$(COLOR_CYAN)' 'setup' '$(COLOR_RESET)' 'Cria venv/ somente se ainda não existir.'
	@printf '  %s%-18s%s %s\n' '$(COLOR_CYAN)' 'install' '$(COLOR_RESET)' 'Instala requirements.txt no interpretador configurado.'
	@printf '  %s%-18s%s %s\n' '$(COLOR_CYAN)' 'run' '$(COLOR_RESET)' 'Abre a simulação interativa Python.'
	@printf '  %s%-18s%s %s\n' '$(COLOR_CYAN)' 'slides' '$(COLOR_RESET)' 'Serve a apresentação em http://localhost:$(PORT).'
	@printf '  %s%-18s%s %s\n' '$(COLOR_CYAN)' 'test' '$(COLOR_RESET)' 'Executa testes Python e JavaScript (Chrome headless, se disponível).'
	@printf '  %s%-18s%s %s\n' '$(COLOR_CYAN)' 'validate' '$(COLOR_RESET)' 'Reproduz os experimentos e atualiza o CSV.'
	@printf '  %s%-18s%s %s\n' '$(COLOR_CYAN)' 'check' '$(COLOR_RESET)' 'Executa testes, experimentos e git diff --check.'
	@printf '  %s%-18s%s %s\n' '$(COLOR_CYAN)' 'clean' '$(COLOR_RESET)' 'Remove caches e arquivos .tmp.'
	@printf '%s\n' 'Linux/macOS: make setup install | Windows: make setup install (com GNU Make e Python Launcher).'

setup:
	@if [ -x "$(VENV_PYTHON)" ]; then \
		printf '%s\n' 'Ambiente virtual existente; preservado.'; \
	else \
		printf '%s\n' 'Criando ambiente virtual venv/ ...'; \
		$(PYTHON_BOOTSTRAP) $(PYTHON_BOOTSTRAP_ARGS) -m venv venv; \
	fi

install: setup
	$(PYTHON) -m pip install -r requirements.txt

run: setup
	$(PYTHON) braco_robotico_2d.py

slides: setup
	$(PYTHON) -m http.server $(PORT) --bind 127.0.0.1 --directory apresentacao_web

test: test-python test-javascript

test-python: setup
	$(PYTHON) -m unittest discover -s tests -v

test-javascript: setup
	BROWSER="$(BROWSER)" $(PYTHON) scripts/test_javascript.py

validate: setup
	$(PYTHON) scripts/gerar_validacao.py

check: test validate
	git diff --check

clean:
	$(PYTHON_CLEAN) scripts/clean.py
