"""Checks that the coursework's data files still load and that the BENV0088 Morris
sensitivity analysis runs on the committed results (without Colab or plotting)."""
import json
from pathlib import Path

import nbformat
import numpy as np
import pytest
from SALib.analyze import morris
from SALib.util import read_param_file

ROOT = Path(__file__).resolve().parent.parent
SA = ROOT / "BENV0088 - Integrated Building Systems Simulation" / "3. Sensitivty Analysis - Python SALib"


@pytest.mark.parametrize("path", sorted(ROOT.rglob("*.json")), ids=lambda p: p.name)
def test_json_parses(path):
    json.loads(path.read_text(encoding="utf-8"))


@pytest.mark.parametrize("path", sorted(ROOT.rglob("*.ipynb")), ids=lambda p: p.name)
def test_notebook_is_valid(path):
    nbformat.validate(nbformat.read(path, as_version=4))


def test_morris_analysis_runs_on_the_results():
    problem = read_param_file(str(SA / "parameter_file.txt"))
    d = problem["num_vars"]
    data = np.loadtxt(SA / "2166.txt")
    assert data.shape[1] == d + 2, "expected the inputs, then kgCO2 and %ComfTime"
    n = data.shape[0] // (d + 1)
    assert n > 0
    x = data[: n * (d + 1), :d]
    for col in (d, d + 1):  # kgCO2, %ComfTime, as in all_sa_morris.py
        si = morris.analyze(problem, x, data[: n * (d + 1), col])
        assert len(si["mu_star"]) == d
        assert np.all(np.isfinite(si["mu_star"]))
