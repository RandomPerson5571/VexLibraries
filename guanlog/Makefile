PYTHON ?= python3
CXX ?= c++
.PHONY: template test
.DEFAULT_GOAL := template
template:
	$(PYTHON) scripts/package.py
test:
	$(PYTHON) scripts/test_host.py
	$(PYTHON) -m unittest discover -s tests -v
