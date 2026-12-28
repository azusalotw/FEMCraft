"""python3 -m unittest discover verification/abaqus

A stand-in for the Abaqus objects is enough: odb_to_csv.py only reads attributes.
"""
import io
import os
import sys
import tempfile
import types
import unittest
from types import SimpleNamespace as Fake

import odb_to_csv


def value(data, node=None, element=None, point=None, section=None, double=False):
    return Fake(precision="DOUBLE_PRECISION" if double else "SINGLE_PRECISION",
                data=None if double else data, dataDouble=data if double else None,
                nodeLabel=node, elementLabel=element, integrationPoint=point,
                sectionPoint=Fake(number=section) if section else None)


def database(kind):
    outputs = {
        "U": Fake(componentLabels=("U1", "U2"), values=[value((0.5, -1.0), node=3)]),
        "S": Fake(componentLabels=("S11",), values=[value((7.0,), element=2, point=4, section=5, double=True)]),
        "PEEQ": Fake(componentLabels=(), values=[value(0.25, element=2, point=1)]),
        "V": Fake(componentLabels=("V1",), values=[value((9.0,), node=1)]),
    }
    frame = Fake(frameValue=0.1, fieldOutputs=outputs)
    part = Fake(elements=[Fake(type=kind)])
    return Fake(steps={"STEP-1": Fake(frames=[frame], totalTime=0.0)}, close=lambda: None,
                rootAssembly=Fake(instances={"PART-1-1": part}))


class Conversion(unittest.TestCase):
    def test_values(self):
        self.assertEqual(odb_to_csv.values(value((1.0, 2.0)), False), (1.0, 2.0))
        self.assertEqual(odb_to_csv.values(value(3.0, double=True), True), (3.0,))

    def test_place(self):
        self.assertEqual(odb_to_csv.place(value(0, node=8)), (8, 0, 0))
        self.assertEqual(odb_to_csv.place(value(0, element=8, point=1, section=5)), (8, 1, 5))
        self.assertEqual(odb_to_csv.place(value(0, element=8, point=2)), (8, 2, 0))

    def test_rows_skip_section_points_of_solids(self):
        frame = database("C3D8R").steps["STEP-1"].frames[0]
        self.assertIn(("S11", 2, 4, 0, 7.0), list(odb_to_csv.rows(frame, True)))
        self.assertIn(("S11", 2, 4, 5, 7.0), list(odb_to_csv.rows(frame, False)))
        self.assertIn(("PEEQ", 2, 1, 0, 0.25), list(odb_to_csv.rows(frame, True)))

    def test_convert(self):
        out = io.StringIO()
        odb_to_csv.convert(database("S4R"), out)
        self.assertEqual(out.getvalue().splitlines(), [
            "time,component,label,point,section,value",
            "0.1,U1,3,0,0,0.5", "0.1,U2,3,0,0,-1", "0.1,S11,2,4,5,7", "0.1,PEEQ,2,1,0,0.25"])

    def test_later_steps_continue_the_time(self):
        odb = database("C3D8")
        odb.steps["STEP-1"].totalTime = 1.0
        out = io.StringIO()
        odb_to_csv.convert(odb, out)
        self.assertTrue(all(line.startswith("1.1,") for line in out.getvalue().splitlines()[1:]))

    def test_main_writes_next_to_the_odb(self):
        module = types.ModuleType("odbAccess")
        module.openOdb = lambda path, readOnly: database("C3D8")
        sys.modules["odbAccess"] = module
        self.addCleanup(sys.modules.pop, "odbAccess")
        with tempfile.TemporaryDirectory() as folder:
            odb_to_csv.main([os.path.join(folder, "job.odb")])
            with open(os.path.join(folder, "job.csv")) as made:
                self.assertIn("0.1,S11,2,4,0,7\n", made.read())


if __name__ == "__main__":
    unittest.main()
