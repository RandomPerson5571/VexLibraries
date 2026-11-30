PYTHON ?= python3
CXX ?= c++
.DEFAULT_GOAL := template
.PHONY: template check-template test integration

template:
	$(PYTHON) scripts/package.py

check-template:
	$(PYTHON) scripts/package.py --check

test:
	CXX="$(CXX)" $(PYTHON) scripts/test_host.py

integration: check-template test
	$(PYTHON) scripts/test_pros.py
