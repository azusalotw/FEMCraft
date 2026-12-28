# -*- coding: utf-8 -*-
"""Write the results in Abaqus .odb files to .csv for FEMCraft.

    abaqus python odb_to_csv.py explicit_c3d8r.odb [more.odb ...]
"""
from __future__ import print_function

import sys

VARIABLES = ("U", "UR", "RF", "RM", "S", "PEEQ")


def values(value, scalar):
    """Components of one field value, in double precision when available."""
    double = str(value.precision) == "DOUBLE_PRECISION"
    data = value.dataDouble if double else value.data
    return (data,) if scalar else tuple(data)


def place(value):
    """(node or element label, integration point, section point); 0 when absent."""
    if value.integrationPoint is None:
        return value.nodeLabel, 0, 0
    section = value.sectionPoint.number if value.sectionPoint else 0
    return value.elementLabel, value.integrationPoint, section


def rows(frame, solid):
    """Yield (component, label, point, section, value) for one frame."""
    for name in VARIABLES:
        if name not in frame.fieldOutputs.keys():
            continue
        field = frame.fieldOutputs[name]
        names = tuple(field.componentLabels) or (name,)
        for value in field.values:
            label, point, section = place(value)
            if point and solid:
                section = 0
            for component, number in zip(names, values(value, not field.componentLabels)):
                yield component, label, point, section, float(number)


def convert(odb, out):
    """Write every frame of every step."""
    out.write("time,component,label,point,section,value\n")
    solid = not any(e.type.startswith("S4") for i in odb.rootAssembly.instances.values() for e in i.elements[:1])
    for step in odb.steps.values():
        # Total time, so that later steps do not overwrite earlier ones.
        for frame in step.frames:
            for row in rows(frame, solid):
                out.write("%.9g,%s,%d,%d,%d,%.9g\n" % ((step.totalTime + frame.frameValue,) + row))


def main(paths):
    from odbAccess import openOdb
    for path in paths:
        odb = openOdb(path, readOnly=True)
        name = path[:-4] + ".csv" if path.lower().endswith(".odb") else path + ".csv"
        with open(name, "w") as out:
            convert(odb, out)
        odb.close()
        print("wrote", name)


if __name__ == "__main__":
    main(sys.argv[1:])
