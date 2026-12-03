#!/usr/bin/env python3
"""Plano exacto de la casa: corta las mallas de CoppeliaSim con planos horizontales.

Con la escena abierta en CoppeliaSim (cualquier estado), lee todas las formas de /house (paredes,
puertas y muebles; no SAM ni personas), corta sus triángulos a las alturas `--z` y rasteriza los
segmentos en una rejilla. Sirve para planear rutas y como referencia para evaluar el mapa del SLAM
(lo que ve el láser de SAM, a 0.22 m del piso).

    ~/.venvs/yolo_pf/bin/python -I sam_coppelia/tools/house_floorplan.py --port 23010

Salida (frame "world" de CoppeliaSim): maps/house_floorplan.png (negro = ocupado) y
maps/house_floorplan.yaml (formato map_server, origin = esquina inferior izquierda).
"""
import argparse
import math
import os

import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from PIL import Image

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


# El corte se hace dentro de CoppeliaSim: mandar las mallas por el remote API (450 mil triángulos)
# lo deja colgado minutos. Devuelve una lista plana x0, y0, x1, y1, ...
SLICE_LUA = """
function floorplanSlice(zs)
    local out = {}
    for _, h in ipairs(sim.getObjectsInTree(sim.getObject('/house'), sim.sceneobject_shape)) do
        if sim.getObjectInt32Param(h, sim.objintparam_visible) == 1 then
            local v, idx = sim.getShapeMesh(h)
            local m = sim.getObjectMatrix(h, sim.handle_world)
            local w = {}
            local zmin, zmax = math.huge, -math.huge
            for k = 0, #v / 3 - 1 do
                local x, y, z = v[3 * k + 1], v[3 * k + 2], v[3 * k + 3]
                local X = m[1] * x + m[2] * y + m[3] * z + m[4]
                local Y = m[5] * x + m[6] * y + m[7] * z + m[8]
                local Z = m[9] * x + m[10] * y + m[11] * z + m[12]
                w[3 * k + 1], w[3 * k + 2], w[3 * k + 3] = X, Y, Z
                if Z < zmin then zmin = Z end
                if Z > zmax then zmax = Z end
            end
            for _, zc in ipairs(zs) do
                if zmin < zc and zc < zmax then
                    for t = 0, #idx / 3 - 1 do
                        local p = {}
                        for e = 0, 2 do
                            local i = idx[3 * t + 1 + e]
                            local j = idx[3 * t + 1 + (e + 1) % 3]
                            local di, dj = w[3 * i + 3] - zc, w[3 * j + 3] - zc
                            if (di < 0) ~= (dj < 0) then
                                local f = di / (di - dj)
                                p[#p + 1] = w[3 * i + 1] + f * (w[3 * j + 1] - w[3 * i + 1])
                                p[#p + 1] = w[3 * i + 2] + f * (w[3 * j + 2] - w[3 * i + 2])
                            end
                        end
                        if #p == 4 then
                            for q = 1, 4 do out[#out + 1] = p[q] end
                        end
                    end
                end
            end
        end
    end
    return out
end
"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--z", type=float, nargs="+", default=[0.10, 0.22, 0.40],
                    help="alturas de corte (m); ocupado si algún corte toca la celda")
    ap.add_argument("--res", type=float, default=0.05)
    ap.add_argument("--out", default=os.path.join(PKG, "maps", "house_floorplan"))
    a = ap.parse_args()

    sim = RemoteAPIClient(port=a.port).require("sim")
    sim.executeLuaCode(SLICE_LUA)
    ok, flat = sim.executeLuaCode(f"return floorplanSlice({{{', '.join(str(z) for z in a.z)}}})")
    segs = np.array(flat, float).reshape(-1, 2, 2)
    lo = segs.reshape(-1, 2).min(0) - 0.5
    hi = segs.reshape(-1, 2).max(0) + 0.5
    w, hgt = (np.ceil((hi - lo) / a.res)).astype(int)
    grid = np.zeros((hgt, w), np.uint8)
    for (x0, y0), (x1, y1) in segs:
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / (a.res / 3)))
        xs = np.linspace(x0, x1, n)
        ys = np.linspace(y0, y1, n)
        cx = ((xs - lo[0]) / a.res).astype(int)
        cy = ((ys - lo[1]) / a.res).astype(int)
        grid[cy, cx] = 1
    img = np.where(grid[::-1], 0, 254).astype(np.uint8)  # fila 0 = y máxima
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    Image.fromarray(img).save(a.out + ".png")
    with open(a.out + ".yaml", "w") as f:
        f.write(f"image: {os.path.basename(a.out)}.png\nmode: trinary\nresolution: {a.res}\n"
                f"origin: [{lo[0]:.3f}, {lo[1]:.3f}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    print(f"{len(segs)} segmentos, {w}x{hgt} celdas, origin ({lo[0]:.2f}, {lo[1]:.2f}) -> {a.out}.png")


if __name__ == "__main__":
    main()
