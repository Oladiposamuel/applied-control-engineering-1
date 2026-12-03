PYTHON := .venv/bin/python
PROJECT := projects/01-water-tank
PROJECT2 := projects/02-coupled-two-tank
PROJECT3 := projects/03-train-motion-control
PROJECT4 := projects/04-vehicle-longitudinal-control
VEHICLE_ENV := PYTHONPATH=$(PROJECT4)/src MPLBACKEND=Agg MPLCONFIGDIR=.cache/matplotlib
RUN_ENV := PYTHONPATH=$(PROJECT)/src MPLBACKEND=Agg MPLCONFIGDIR=.cache/matplotlib

.PHONY: setup test run test-train run-train clean-results

setup:
	python3 -m venv .venv
	$(PYTHON) -m pip install --upgrade pip
	$(PYTHON) -m pip install -r $(PROJECT)/requirements.txt
	$(PYTHON) -m pip install -r $(PROJECT3)/requirements.txt

test:
	$(RUN_ENV) $(PYTHON) -m unittest discover -s $(PROJECT)/tests -v
	PYTHONPATH=$(PROJECT2)/src MPLBACKEND=Agg MPLCONFIGDIR=.cache/matplotlib $(PYTHON) -m unittest discover -s $(PROJECT2)/tests -v
	PYTHONPATH=$(PROJECT3)/src MPLBACKEND=Agg MPLCONFIGDIR=.cache/matplotlib $(PYTHON) -m unittest discover -s $(PROJECT3)/tests -v

run:
	$(RUN_ENV) $(PYTHON) -m water_tank.tank_simulation
	$(RUN_ENV) $(PYTHON) -m water_tank.feedback_control
	$(RUN_ENV) $(PYTHON) -m water_tank.pi_control
	PYTHONPATH=$(PROJECT2)/src MPLBACKEND=Agg MPLCONFIGDIR=.cache/matplotlib $(PYTHON) -m two_tank.experiments
	PYTHONPATH=$(PROJECT3)/src MPLBACKEND=Agg MPLCONFIGDIR=.cache/matplotlib $(PYTHON) -m train_motion.experiments --all

test-train:
	PYTHONPATH=$(PROJECT3)/src MPLBACKEND=Agg MPLCONFIGDIR=.cache/matplotlib $(PYTHON) -m unittest discover -s $(PROJECT3)/tests -v

run-train:
	PYTHONPATH=$(PROJECT3)/src MPLBACKEND=Agg MPLCONFIGDIR=.cache/matplotlib $(PYTHON) -m train_motion.experiments --all

clean-results:
	find $(PROJECT)/results -type f \( -name '*.png' -o -name '*.txt' \) -delete

.PHONY: vehicle-test vehicle-results vehicle-animations vehicle-parity
vehicle-test:
	$(VEHICLE_ENV) $(PYTHON) -m pytest -q $(PROJECT4)/tests

vehicle-results:
	$(VEHICLE_ENV) $(PYTHON) -m vehicle.cli run-all

vehicle-animations:
	$(VEHICLE_ENV) $(PYTHON) -m vehicle.cli animate

vehicle-parity:
	npm --prefix apps/control-lab run build

