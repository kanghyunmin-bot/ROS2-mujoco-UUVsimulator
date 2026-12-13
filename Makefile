# The documentation toolchain is independent of the simulator and ROS workspace.
.DEFAULT_GOAL := help
DOC_ENV ?= .venv-docs
export PATH := $(abspath $(DOC_ENV))/bin:$(abspath $(DOC_ENV))/os/usr/bin:$(PATH)
export LD_LIBRARY_PATH := $(abspath $(DOC_ENV))/os/usr/lib/x86_64-linux-gnu$(if $(LD_LIBRARY_PATH),:$(LD_LIBRARY_PATH))
export PYTHONDONTWRITEBYTECODE := 1
export DISABLE_MKDOCS_2_WARNING := true
export NO_MKDOCS_2_WARNING := 1
.PHONY: help docs-setup docs docs-serve docs-check docs-api docs-snapshot

help:
	@echo 'make docs-setup | docs | docs-serve | docs-check [BASE=origin/main] | docs-api | docs-snapshot VERSION=vX.Y.Z'

docs-setup:
	python3 -m venv $(DOC_ENV)
	$(DOC_ENV)/bin/python -m pip install -r docx/requirements.txt
	@doxygen --version && dot -V

docs:
	$(DOC_ENV)/bin/mkdocs build --strict

docs-serve:
	$(DOC_ENV)/bin/mkdocs serve --dev-addr 127.0.0.1:8000 --watch uuv_mujoco/current/bridge --watch uuv_mujoco/current/physics --watch uuv_mujoco/current/sim/physics --watch rospkg/src/kmu26_auv_buoy_vision_control/include

docs-api: docs
	$(DOC_ENV)/bin/python tools/check_doc_api.py --update

docs-check: docs
	$(DOC_ENV)/bin/python -m unittest discover -s tools -p 'test_doc_api.py'
	$(DOC_ENV)/bin/python tools/check_doc_api.py $(if $(BASE),--base "$(BASE)")

docs-snapshot: docs-check
	@test -n "$(VERSION)" && git check-ref-format "refs/tags/$(VERSION)"
	@test -z "$$(git status --porcelain)" || { echo 'Commit changes before taking a snapshot.'; exit 1; }
	@! git cat-file -e "docs-versions:$(VERSION)/index.html" 2>/dev/null || { echo 'Version already exists.'; exit 1; }
	$(DOC_ENV)/bin/mike deploy --ignore-remote-status --branch docs-versions "$(VERSION)"
