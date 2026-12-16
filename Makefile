# The documentation toolchain is independent of the simulator and ROS workspace.
.DEFAULT_GOAL := help
SIM_ENV ?= .venv
PYTHON ?= $(SIM_ENV)/bin/python
DEVICE ?= cpu
DEVICE_FLAGS = --device $(DEVICE) $(if $(filter 0,$(GRAPH)),--no-cuda-graph,$(if $(filter 1,$(GRAPH)),--cuda-graph))
RUNNER := uuv_mujoco/run_uuv_mujoco.py
DOC_ENV ?= .venv-docs
DOC_TARGETS := docs-setup docs docs-serve docs-api docs-check docs-snapshot
$(DOC_TARGETS): export PATH := $(abspath $(DOC_ENV))/bin:$(abspath $(DOC_ENV))/os/usr/bin:$(PATH)
$(DOC_TARGETS): export LD_LIBRARY_PATH := $(abspath $(DOC_ENV))/os/usr/lib/x86_64-linux-gnu$(if $(LD_LIBRARY_PATH),:$(LD_LIBRARY_PATH))
export PYTHONDONTWRITEBYTECODE := 1
export DISABLE_MKDOCS_2_WARNING := true
export NO_MKDOCS_2_WARNING := 1
.PHONY: help docs-setup docs docs-serve docs-check docs-api docs-snapshot

help:
	@echo 'make agent-install | agent-status | agent-check | agent-verify | agent-handoff | agent-watch MODE=status'
	@echo 'make fluid-cpu  (optional Standard CPU loads, C++17 and OpenMP)'
	@echo 'make research-setup | research | transport-check | ros2-adapter | blue-setup | blue | viser-setup | viser | motion-check | web-setup | web'
	@echo 'make setup | run | sitl-setup | sitl | headless [ARGS="--steps 2000"] | test | test-jazzy | ros2-build | ros2'
	@echo 'make docs-setup | docs | docs-serve | docs-check [BASE=origin/main] | docs-api | docs-snapshot VERSION=vX.Y.Z'

.PHONY: fluid-cpu
fluid-cpu:
	$(CXX) -std=c++17 -O3 -fPIC -shared -fopenmp -fno-fast-math -ffp-contract=off \
		uuv_mujoco/physics/cpu_fluid.cpp -o uuv_mujoco/physics/_cpu_fluid.so

.PHONY: setup run headless test
setup:
	python3 -m venv $(SIM_ENV)
	$(PYTHON) -m pip install -r requirements.txt

run:
	$(PYTHON) $(RUNNER) $(DEVICE_FLAGS) $(ARGS)

headless:
	$(PYTHON) $(RUNNER) --headless $(DEVICE_FLAGS) $(ARGS)

test:
	$(PYTHON) -m pytest -q tests

.PHONY: test-jazzy
test-jazzy:
	SIM_ENV=$(SIM_ENV) PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 bash -ec 'source ros2/env.bash && "$(PYTHON)" -c "import rosgraph_msgs.msg" && $(MAKE) test'

.PHONY: research-setup research
research-setup: sitl-setup
	$(PYTHON) -m pip install -r requirements-research.txt

research:
ifdef WORLDS
	@test "$(DEVICE)" = cuda || { echo "Independent worlds require DEVICE=cuda" >&2; exit 2; }
	$(PYTHON) -m tools.vehicle_worlds --worlds $(WORLDS) $(if $(filter 0,$(GRAPH)),--no-cuda-graph) --output "$(if $(OUTPUT),$(OUTPUT),logs/worlds-$(WORLDS)-$$(date +%Y%m%d-%H%M%S))" $(ARGS)
else
	SIM_ENV=$(SIM_ENV) $(PYTHON) -m uuv_mujoco.sitl --zenoh --profile bluerov2_cfd $(DEVICE_FLAGS) $(ARGS)
endif

.PHONY: transport-check ros2-adapter
transport-check:
	$(PYTHON) -m tools.verify_native_sitl $(ARGS)

ros2-adapter:
	SIM_ENV=$(SIM_ENV) bash ros2/zenoh_adapter.bash $(ARGS)

.PHONY: blue-setup viser-setup viser blue motion-check
blue-setup: research-setup
	$(PYTHON) -m pip install -r requirements-station.txt

viser-setup: research-setup
	$(PYTHON) -m pip install -r requirements-viser.txt

viser:
	$(PYTHON) -m uuv_mujoco.viser_app --viewer viser $(DEVICE_FLAGS) $(ARGS)

blue:
	$(PYTHON) -m uuv_mujoco.viser_app --profile bluerov2_cad $(DEVICE_FLAGS) $(ARGS)

motion-check:
	$(PYTHON) -m tools.motion_check $(ARGS)

.PHONY: web-setup web
web-setup: research-setup
	$(PYTHON) -m pip install -r requirements-viewer.txt

web:
	$(PYTHON) tools/zenoh_view.py $(ARGS)

.PHONY: sitl-setup sitl
sitl-setup:
	$(PYTHON) -m pip install -r requirements-mavsdk.txt

sitl:
	SIM_ENV=$(SIM_ENV) $(PYTHON) -m uuv_mujoco.sitl $(ARGS)

.PHONY: ros2-build ros2
ros2-build:
	bash -ec 'source /opt/ros/jazzy/setup.bash && cd ros2 && colcon build --base-paths src'

ros2:
	SIM_ENV=$(SIM_ENV) bash ros2/run.bash $(ARGS)

docs-setup:
	python3 -m venv $(DOC_ENV)
	$(DOC_ENV)/bin/python -m pip install -r docx/requirements.txt
	@doxygen --version && dot -V

docs:
	$(DOC_ENV)/bin/mkdocs build --strict

docs-serve:
	$(DOC_ENV)/bin/mkdocs serve --dev-addr 127.0.0.1:8000 --watch uuv_mujoco/pilot.py --watch uuv_mujoco/viser_app.py --watch uuv_mujoco/station_viewer.py --watch uuv_mujoco/viser_scene.py --watch uuv_mujoco/mavsdk_client.py --watch uuv_mujoco/sitl.py --watch uuv_mujoco/zenoh_vehicle.py --watch uuv_mujoco/bridge --watch uuv_mujoco/physics --watch uuv_mujoco/sim/physics --watch include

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

# Run the repository automation even before a simulator virtual environment exists.
AGENT_TASKS := install status check setup build run test verify integration benchmark profile review docs report handoff watch uninstall selftest
AGENT_TARGETS := $(addprefix agent-,$(AGENT_TASKS))
.PHONY: $(AGENT_TARGETS)
$(AGENT_TARGETS): export DEVICE := $(DEVICE)
$(AGENT_TARGETS):
	@python3 scripts/automation/agent.py $(@:agent-%=%)
