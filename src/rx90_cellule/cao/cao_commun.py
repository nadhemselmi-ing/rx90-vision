"""Outils CAO communs (CadQuery -> COLLADA), repris de rx90_description/cao/rx90_meshes.py.
Unites des formes : mm ; export en metres."""
import math

import cadquery as cq
import numpy as np

V = cq.Vector


def W(shape):
    return cq.Workplane('XY').newObject([shape])


def Cyl(r, p0, p1):
    """Cylindre de rayon r de p0 a p1."""
    d = V(*p1) - V(*p0)
    return cq.Solid.makeCylinder(r, d.Length, V(*p0), d.normalized())


def Cone(r0, r1, p0, p1):
    d = V(*p1) - V(*p0)
    return cq.Solid.makeCone(r0, r1, d.Length, V(*p0), d.normalized())


def Box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def conge(shape, r, selecteur=None):
    """Arrondit les aretes (toutes, ou celles du selecteur CadQuery). Sans effet si l'operation echoue."""
    try:
        wp = W(shape).edges(selecteur) if selecteur else W(shape).edges()
        return wp.fillet(r).val()
    except Exception:
        return shape


def union(*formes):
    s = formes[0]
    for f in formes[1:]:
        s = s.fuse(f)
    return s.clean()


# ================================================================== maillage et export COLLADA
def tessellate(sh, tol=0.25, ang=0.2):
    v, t = sh.tessellate(tol, ang)
    return np.array([p.toTuple() for p in v]) / 1000.0, np.array(t, dtype=np.int64)


def lisser(v, f, angle_deg=35.0):
    """Normales par sommet, aretes vives conservees au-dela de angle_deg."""
    import trimesh
    m = trimesh.Trimesh(v, f, process=True)
    ms = trimesh.graph.smooth_shade(m, angle=math.radians(angle_deg))
    return np.asarray(ms.vertices), np.asarray(ms.faces), np.asarray(ms.vertex_normals)


def ecrire_dae(chemin, parties):
    """parties : liste de (vertices m, faces, normales, couleur)."""
    geoms, mats, effets, inst = [], [], [], []
    for i, (v, f, n, c) in enumerate(parties):
        gid, mid, eid = f'g{i}', f'm{i}', f'e{i}'
        effets.append(f'''<effect id="{eid}"><profile_COMMON><technique sid="common"><phong>
<ambient><color>{c[0]*0.35:.4f} {c[1]*0.35:.4f} {c[2]*0.35:.4f} 1</color></ambient>
<diffuse><color>{c[0]:.4f} {c[1]:.4f} {c[2]:.4f} 1</color></diffuse>
<specular><color>0.25 0.25 0.25 1</color></specular><shininess><float>24</float></shininess>
</phong></technique></profile_COMMON></effect>''')
        mats.append(f'<material id="{mid}" name="{mid}"><instance_effect url="#{eid}"/></material>')
        pos = ' '.join(f'{x:.6f}' for x in v.ravel())
        nor = ' '.join(f'{x:.5f}' for x in n.ravel())
        # chaque coin de triangle porte 2 indices (position, normale) : les normales sont une entree
        # separee, sinon le chargeur COLLADA de Gazebo fusionne les sommets de meme position
        # et les aretes vives deviennent des degrades sombres
        idx = ' '.join(f'{int(x)} {int(x)}' for x in f.ravel())
        geoms.append(f'''<geometry id="{gid}" name="{gid}"><mesh>
<source id="{gid}-p"><float_array id="{gid}-pa" count="{v.size}">{pos}</float_array>
<technique_common><accessor source="#{gid}-pa" count="{len(v)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<source id="{gid}-n"><float_array id="{gid}-na" count="{n.size}">{nor}</float_array>
<technique_common><accessor source="#{gid}-na" count="{len(n)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<vertices id="{gid}-v"><input semantic="POSITION" source="#{gid}-p"/></vertices>
<triangles material="{mid}" count="{len(f)}"><input semantic="VERTEX" source="#{gid}-v" offset="0"/><input semantic="NORMAL" source="#{gid}-n" offset="1"/><p>{idx}</p></triangles>
</mesh></geometry>''')
        inst.append(f'''<instance_geometry url="#{gid}"><bind_material><technique_common>
<instance_material symbol="{mid}" target="#{mid}"/></technique_common></bind_material></instance_geometry>''')
    xml = f'''<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><contributor><authoring_tool>rx90_meshes.py (CadQuery)</authoring_tool></contributor>
<unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_effects>{''.join(effets)}</library_effects>
<library_materials>{''.join(mats)}</library_materials>
<library_geometries>{''.join(geoms)}</library_geometries>
<library_visual_scenes><visual_scene id="scene" name="scene"><node id="piece" name="piece">{''.join(inst)}</node></visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
'''
    with open(chemin, 'w') as fh:
        fh.write(xml)


