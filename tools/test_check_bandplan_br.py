# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Tests for check_bandplan_br.py.

Run as: python3 -m unittest tools/test_check_bandplan_br.py
"""

import os
import subprocess
import sys
import tempfile
import unittest
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
CHECKER = os.path.join(HERE, "check_bandplan_br.py")

FM = ("Canal;Frequência;Medida;Município\n"
      "201;88,1;MHz;Florianópolis - SC\n"
      "300;107,9;MHz;Porto Alegre - RS\n")
AM = "Frequência;Medida;Município\n1000;kHz;São Paulo - SP\n"
TV = "Canal;Frequência;Medida;Município\n14;473;MHz;Curitiba - PR\n"


class CheckBandplanBr(unittest.TestCase):
    def run_checker(self, members):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "planos_basicos.zip")
            with zipfile.ZipFile(path, "w") as zf:
                for name, text in members.items():
                    zf.writestr(name, text.encode("utf-8"))
            p = subprocess.run([sys.executable, "-I", CHECKER, path],
                               capture_output=True, text=True)
        return p.returncode, p.stdout + p.stderr

    def test_rows_on_the_plan_pass(self):
        code, out = self.run_checker(
            {"PBFM.csv": FM, "PBOM.csv": AM, "PBTVD.csv": TV})
        self.assertEqual(code, 0, out)

    def test_files_in_a_folder_and_lower_case_are_found(self):
        code, out = self.run_checker(
            {"dados/pbfm.csv": FM, "dados/PBOM.CSV": AM, "PBTVD.csv": TV})
        self.assertEqual(code, 0, out)
        self.assertNotIn("not in the ZIP", out, out)

    def test_a_missing_file_fails(self):
        code, out = self.run_checker({"PBFM.csv": FM, "PBOM.csv": AM})
        self.assertEqual(code, 1, out)
        self.assertIn("PBTVD.csv: not in the ZIP", out, out)

    def test_a_changed_layout_fails(self):
        code, out = self.run_checker(
            {"PBFM.csv": "Numero;Freq\n201;88,1\n", "PBOM.csv": AM,
             "PBTVD.csv": TV})
        self.assertEqual(code, 1, out)
        self.assertIn("no channel or frequency column", out, out)

    def test_an_empty_file_fails(self):
        code, out = self.run_checker(
            {"PBFM.csv": "", "PBOM.csv": AM, "PBTVD.csv": TV})
        self.assertEqual(code, 1, out)

    def test_a_row_off_the_plan_fails(self):
        code, out = self.run_checker(
            {"PBFM.csv": FM + "201;95,0;MHz;Joinville - SC\n",
             "PBOM.csv": AM, "PBTVD.csv": TV})
        self.assertEqual(code, 1, out)
        self.assertIn("channel 201 listed at 95.000 MHz", out, out)


if __name__ == "__main__":
    unittest.main()
