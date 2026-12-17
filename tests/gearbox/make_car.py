"""Copies car.c for the gearbox test, with the world's collision lookup swapped for an endless flat floor."""
import re, sys

src = open(sys.argv[1]).read()
for name in ("MultiFindFloorInBoxM", "findfloor"):
    src, n = re.subn(r"(?m)^void %s\(([^;{]*)\) \{" % name, r"void World_%s(\1) {" % name, src)
    assert n == 1, name
src += """
void MultiFindFloorInBoxM(int pNum_rays, br_vector3* a, br_vector3* b, br_vector3* nor, br_scalar* d, tCar_spec* c, int* mat_ref) {
    for (int i = 0; i < pNum_rays; i++) {
        d[i] = a[i].v[1] / -b->v[1];
        BrVector3Set(&nor[i], 0.f, 1.f, 0.f);
        mat_ref[i] = 0;
    }
}
void findfloor(br_vector3* a, br_vector3* b, br_vector3* nor, br_scalar* d) {
    *d = a->v[1] / -b->v[1];
    BrVector3Set(nor, 0.f, 1.f, 0.f);
}
"""
open(sys.argv[2], "w").write(src)
