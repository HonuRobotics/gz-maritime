#!/usr/bin/env python3
# Copyright 2026 Honu Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Build the visual meshes of kai_gazebo's accessory models, one .glb each.

Run it in Blender, with the models directory after the two dashes:

    blender --background --factory-startup --python build_accessory_meshes.py -- \
        kai_gazebo/models [--only <model>] [--size 2048] [--samples 64]

It writes ``<model>/meshes/<model>_visual.glb`` for ``velodyne_vlp16``,
``ouster_os0_128``, ``stereolabs_zed2``, ``hydrophone_array``,
``sensor_tower`` and ``electronics_box``, all modeled here, the products from their makers'
published dimensions, following the Honu glTF Asset Profile
(https://github.com/HonuRobotics/gltf-robotics, docs/profile.md):

- One file is one part: one scene, one node without a transform, one mesh,
  named for the part.
- The file is in glTF's own axes, +Y up and the part's front toward +Z, so
  its visual in the model's SDF carries ``<pose>... 1.5708 0 1.5708</pose>``.
  The origin is the model's own.
- One material, whose textures are baked here and embedded as PNG: base
  color, normal, occlusion with roughness and metalness (ORM), and emissive
  where the part has a light. Each part is first built with a procedural
  material per surface (``Surface``) and the lettering as geometry a hair
  above it; Cycles then bakes all of that onto the mesh's own UVs.

The profile's manifest is written afterwards, from the commission beside
this script, with gltf-robotics' own tool, and checked with it:

    gltf-manifest accessories_commission.yaml <model>/meshes/<model>_visual.glb
    gltf-check <model>/meshes/<model>_visual.glb

Geometry is authored in the model's frame (x forward, y left, z up, in
meters) and turned to Blender's front (-Y) just before the export.
"""
import argparse
import json
import math
import os
import struct
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector
import numpy

COPYRIGHT = 'Copyright 2026 Honu Robotics'
CAGE = 0.0005           # how far outside the mesh the bake's rays start
# Gazebo draws a full metal black where it has no surroundings to mirror
# (gltf-robotics issue 1), so the metal texels are scaled down by this factor.
METALLIC = 0.5
STICKER = 0.00012       # how far a label floats over its surface
INK = 0.00022           # and its lettering
GRAIN = 700.0           # the scale of the finest grain a texel can still hold, 1/m


# --- Procedural surfaces ---------------------------------------------------
class Graph:
    """Shorthand for a material's nodes: every method returns an output socket."""

    def __init__(self, tree):
        """Start from the position on the part, in meters."""
        self.tree = tree
        self.position = self.node('ShaderNodeTexCoord').outputs['Object']

    def node(self, kind, **properties):
        """Add a node and set its properties."""
        made = self.tree.nodes.new(kind)
        for name, value in properties.items():
            setattr(made, name, value)
        return made

    def feed(self, socket, value):
        """Give an input socket a value, or link it to an output socket."""
        if isinstance(value, bpy.types.NodeSocket):
            self.tree.links.new(value, socket)
        elif isinstance(value, (int, float)) and socket.type != 'VALUE':
            socket.default_value = (value, value, value, 1.0)[:len(socket.default_value)]
        elif isinstance(value, tuple) and socket.type == 'RGBA':
            socket.default_value = (*value, 1.0)
        else:
            socket.default_value = value

    def math(self, operation, first, second=0.0):
        """Compute with two numbers."""
        made = self.node('ShaderNodeMath', operation=operation)
        self.feed(made.inputs[0], first)
        self.feed(made.inputs[1], second)
        return made.outputs[0]

    def xyz(self, vector=None):
        """Split a vector, the position by default."""
        made = self.node('ShaderNodeSeparateXYZ')
        self.feed(made.inputs[0], vector or self.position)
        return made.outputs

    def noise(self, scale, detail=2.0, vector=None):
        """Return noise between 0 and 1."""
        made = self.node('ShaderNodeTexNoise')
        self.feed(made.inputs['Vector'], vector or self.position)
        made.inputs['Scale'].default_value = scale
        made.inputs['Detail'].default_value = detail
        return made.outputs[0]

    def rings(self, scale, vector=None):
        """Return bands around the z axis, as a lathe leaves them."""
        made = self.node('ShaderNodeTexWave', wave_type='RINGS', rings_direction='Z',
                         wave_profile='SIN')
        self.feed(made.inputs['Vector'], vector or self.position)
        made.inputs['Scale'].default_value = scale
        return made.outputs[0]

    def span(self, value, low, high, new_low, new_high):
        """Map a value from one range onto another, clamped."""
        made = self.node('ShaderNodeMapRange')
        self.feed(made.inputs[0], value)
        for socket, number in zip(made.inputs[1:5], (low, high, new_low, new_high)):
            socket.default_value = number
        return made.outputs[0]

    def blend(self, factor, first, second):
        """Mix two colors."""
        made = self.node('ShaderNodeMix', data_type='RGBA')
        self.feed(made.inputs[0], factor)
        self.feed(made.inputs[6], first)
        self.feed(made.inputs[7], second)
        return made.outputs[2]

    def around(self, radius):
        """Return the distance around the z axis at a radius, and the height."""
        x, y, z = self.xyz()
        return self.math('MULTIPLY', self.math('ARCTAN2', y, x), radius), z


class Surface:
    """A procedural material the bake reads: what a surface is made of."""

    made = []

    def __init__(self, name, color, rough, metal=0.0, emit=None, height=None, bevel=0.0004):
        """Take each property as a number, a color, or a function of a Graph."""
        self.material = bpy.data.materials.new(name)
        self.material.use_nodes = True
        tree = self.material.node_tree
        tree.nodes.clear()
        graph = Graph(tree)
        self.graph = graph
        self.values = {
            'color': color(graph) if callable(color) else color,
            'rough': rough(graph) if callable(rough) else rough,
            'metal': metal,
            'emit': (emit(graph) if callable(emit) else emit) or 0.0,
        }
        # What the normal and occlusion passes see: the relief and round edges.
        self.shader = graph.node('ShaderNodeBsdfPrincipled')
        normal = None
        if height is not None:
            bump = graph.node('ShaderNodeBump')
            bump.inputs['Strength'].default_value = 1.0
            bump.inputs['Distance'].default_value = 1.0
            graph.feed(bump.inputs['Height'], height(graph))
            normal = bump.outputs[0]
        if bevel:
            edge = graph.node('ShaderNodeBevel', samples=8)
            edge.inputs['Radius'].default_value = bevel
            if normal:
                graph.feed(edge.inputs['Normal'], normal)
            normal = edge.outputs[0]
        if normal:
            graph.feed(self.shader.inputs['Normal'], normal)
        self.light = graph.node('ShaderNodeEmission')
        self.output = graph.node('ShaderNodeOutputMaterial')
        Surface.made.append(self)

    def show(self, what):
        """Make the material emit one of its properties, or shade for 'shader'."""
        tree = self.material.node_tree
        for link in list(self.light.inputs['Color'].links):
            tree.links.remove(link)
        if what == 'shader':
            tree.links.new(self.shader.outputs[0], self.output.inputs['Surface'])
            return
        self.graph.feed(self.light.inputs['Color'], self.values[what])
        tree.links.new(self.light.outputs[0], self.output.inputs['Surface'])


def turned_aluminum(name, color, rough=0.30):
    """Aluminum as a lathe leaves it: fine rings around the z axis."""
    def roughness(graph):
        rings = graph.rings(GRAIN)
        return graph.math('ADD', graph.span(rings, 0, 1, rough - 0.06, rough + 0.08),
                          graph.span(graph.noise(300.0), 0.3, 0.7, -0.03, 0.03))
    return Surface(name, color, roughness, metal=1.0,
                   height=lambda graph: graph.math('MULTIPLY', graph.rings(GRAIN), 0.00003))


def blasted_aluminum(name, color, rough=0.42):
    """Anodized, bead blasted aluminum: an even, fine grain."""
    return Surface(
        name, color,
        lambda graph: graph.span(graph.noise(GRAIN, 3.0), 0.3, 0.7, rough - 0.06, rough + 0.06),
        metal=1.0,
        height=lambda graph: graph.math('MULTIPLY', graph.noise(GRAIN, 1.0), 0.00002))


def rubber(name, color=(0.012, 0.012, 0.013), rough=0.78):
    """Molded rubber or a cable's jacket."""
    return Surface(
        name, color,
        lambda graph: graph.span(graph.noise(GRAIN, 2.0), 0.3, 0.7, rough - 0.08, rough + 0.06),
        height=lambda graph: graph.math('MULTIPLY', graph.noise(GRAIN, 1.0), 0.00002))


def plain(name, color, rough, metal=0.0, emit=None, bevel=0.0004):
    """Make a surface with nothing drawn on it."""
    return Surface(name, color, rough, metal=metal, emit=emit, bevel=bevel)


def carbon_fiber(name, radius, tow=0.0022):
    """Make a carbon tube under clear coat: a 2 by 2 twill around the z axis."""
    def weave(graph):
        distance, height = graph.around(radius)
        u = graph.math('DIVIDE', distance, tow)
        v = graph.math('DIVIDE', height, tow)
        diagonal = graph.math('FLOORED_MODULO', graph.math(
            'ADD', graph.math('FLOOR', u), graph.math('FLOOR', v)), 4.0)
        warp = graph.math('LESS_THAN', diagonal, 2.0)
        pillow = graph.math('MULTIPLY',
                            graph.math('SINE', graph.math('MULTIPLY', graph.math('FRACT', u),
                                                          math.pi)),
                            graph.math('SINE', graph.math('MULTIPLY', graph.math('FRACT', v),
                                                          math.pi)))
        return warp, pillow

    def color(graph):
        warp, pillow = weave(graph)
        return graph.blend(graph.math('MULTIPLY', pillow, graph.span(warp, 0, 1, 0.45, 1.0)),
                           (0.008, 0.008, 0.009), (0.038, 0.039, 0.042))

    def roughness(graph):
        return graph.span(weave(graph)[0], 0, 1, 0.30, 0.18)

    return Surface(name, color, roughness, bevel=0.0,
                   height=lambda graph: graph.math('MULTIPLY', weave(graph)[1], 0.00003))


# --- Geometry --------------------------------------------------------------
class Part:
    """The mesh of one part, and the labels that float over it."""

    def __init__(self, name):
        """Start an empty part."""
        self.name = name
        self.bm = bmesh.new()
        self.surfaces = []
        self.labels = []

    def slot(self, surface):
        """Return the material slot of a surface, adding it at first use."""
        if surface not in self.surfaces:
            self.surfaces.append(surface)
        return self.surfaces.index(surface)

    def lathe(self, surface, profile, place=None, segments=48, caps=(True, True)):
        """Turn a (radius, height) profile around the z axis of place; cap its ends or not."""
        place = place or Matrix.Identity(4)
        slot = self.slot(surface)
        rings = []
        for radius, height in profile:
            rings.append([
                self.bm.verts.new(place @ Vector((
                    radius * math.cos(2 * math.pi * i / segments),
                    radius * math.sin(2 * math.pi * i / segments), height)))
                for i in range(segments)])
        faces = []
        for low, high in zip(rings, rings[1:]):
            for i in range(segments):
                j = (i + 1) % segments
                faces.append(self.bm.faces.new((low[i], low[j], high[j], high[i])))
        if caps[0]:
            faces.append(self.bm.faces.new(reversed(rings[0])))
        if caps[1]:
            faces.append(self.bm.faces.new(rings[-1]))
        for face in faces:
            face.material_index = slot

    def fluted(self, surface, profile, count, depth, band, place=None):
        """Turn a profile like a lathe, with count flutes cut depth deep between two heights."""
        place = place or Matrix.Identity(4)
        slot = self.slot(surface)
        segments = 4 * count
        rings = []
        for radius, height in profile:
            cut = depth if band[0] <= height <= band[1] else 0.0
            rings.append([
                self.bm.verts.new(place @ Vector((
                    (radius - (cut if i % 4 > 1 else 0.0)) * math.cos(2 * math.pi * i / segments),
                    (radius - (cut if i % 4 > 1 else 0.0)) * math.sin(2 * math.pi * i / segments),
                    height)))
                for i in range(segments)])
        for low, high in zip(rings, rings[1:]):
            for i in range(segments):
                j = (i + 1) % segments
                self.bm.faces.new((low[i], low[j], high[j], high[i])).material_index = slot

    def beam(self, surface, outline, start, end, up=(0, 0, 1), ends=(True, True)):
        """Extrude an (a, b) outline from start to end; b runs toward up, a to its left."""
        slot = self.slot(surface)
        start, end = Vector(start), Vector(end)
        axis = (end - start).normalized()
        side = Vector(up).cross(axis).normalized()
        rise = axis.cross(side)
        back = [self.bm.verts.new(start + a * side + b * rise) for a, b in outline]
        front = [self.bm.verts.new(end + a * side + b * rise) for a, b in outline]
        faces = []
        if ends[0]:
            faces.append(self.bm.faces.new(reversed(back)))
        if ends[1]:
            faces.append(self.bm.faces.new(front))
        for i in range(len(outline)):
            j = (i + 1) % len(outline)
            faces.append(self.bm.faces.new((back[i], back[j], front[j], front[i])))
        for face in faces:
            face.material_index = slot

    def box(self, surface, low, high):
        """Add a box between two corners."""
        self.prism(surface, [(low[1], low[2]), (high[1], low[2]), (high[1], high[2]),
                             (low[1], high[2])], low[0], high[0])

    def prism(self, surface, outline, x_low, x_high, ends=(True, True)):
        """Extrude a (y, z) outline, counterclockwise seen from +x, along x."""
        slot = self.slot(surface)
        back = [self.bm.verts.new((x_low, y, z)) for y, z in outline]
        front = [self.bm.verts.new((x_high, y, z)) for y, z in outline]
        faces = []
        if ends[0]:
            faces.append(self.bm.faces.new(reversed(back)))
        if ends[1]:
            faces.append(self.bm.faces.new(front))
        for i in range(len(outline)):
            j = (i + 1) % len(outline)
            faces.append(self.bm.faces.new((back[i], back[j], front[j], front[i])))
        for face in faces:
            face.material_index = slot

    def tube(self, surface, points, radius, segments=12):
        """Sweep a circle along a path, as a cable."""
        slot = self.slot(surface)
        points = [Vector(p) for p in points]
        side = Vector((0.3, 1, 0.2)).normalized()
        rings = []
        for i, point in enumerate(points):
            ahead = (points[min(i + 1, len(points) - 1)] - points[max(i - 1, 0)]).normalized()
            side = (side - ahead * side.dot(ahead)).normalized()
            up = ahead.cross(side)
            rings.append([
                self.bm.verts.new(point + radius * (
                    math.cos(2 * math.pi * k / segments) * side
                    + math.sin(2 * math.pi * k / segments) * up))
                for k in range(segments)])
        faces = [self.bm.faces.new(reversed(rings[0])), self.bm.faces.new(rings[-1])]
        for low, high in zip(rings, rings[1:]):
            for k in range(segments):
                j = (k + 1) % segments
                faces.append(self.bm.faces.new((low[k], low[j], high[j], high[k])))
        for face in faces:
            face.material_index = slot

    def label(self, surface, mesh, where):
        """Keep a flat mesh in (u, v, lift) for the bake, placed by where(u, v, lift)."""
        for vert in mesh.vertices:
            vert.co = where(vert.co.x, vert.co.y, vert.co.z)
        mesh.materials.append(surface.material)
        obj = bpy.data.objects.new('label', mesh)
        bpy.context.scene.collection.objects.link(obj)
        self.labels.append(obj)

    def text(self, surface, body, size, where):
        """Letter a surface: where(u, v, lift) places the text's plane."""
        curve = bpy.data.curves.new('text', 'FONT')
        curve.body = body
        curve.size = size
        curve.align_x = 'CENTER'
        curve.align_y = 'CENTER'
        curve.resolution_u = 3
        holder = bpy.data.objects.new('text', curve)
        bpy.context.scene.collection.objects.link(holder)
        graph = bpy.context.evaluated_depsgraph_get()
        mesh = bpy.data.meshes.new_from_object(holder.evaluated_get(graph))
        bpy.data.objects.remove(holder)
        for vert in mesh.vertices:
            vert.co.z = INK
        self.label(surface, mesh, where)

    def shape(self, surface, outlines, where, lift=INK):
        """Draw flat outlines, each a list of (u, v), on a surface."""
        mesh = bpy.data.meshes.new('shape')
        drawing = bmesh.new()
        for outline in outlines:
            drawing.faces.new([drawing.verts.new((u, v, lift)) for u, v in outline])
        bmesh.ops.triangulate(drawing, faces=drawing.faces)
        drawing.to_mesh(mesh)
        drawing.free()
        self.label(surface, mesh, where)

    def sticker(self, surface, width, height, where, steps=24):
        """Put a rectangular sticker, centered on where's origin, on a surface."""
        mesh = bpy.data.meshes.new('sticker')
        grid = bmesh.new()
        bmesh.ops.create_grid(grid, x_segments=steps, y_segments=2, size=0.5)
        for vert in grid.verts:
            vert.co = Vector((vert.co.x * width, vert.co.y * height, STICKER))
        grid.to_mesh(mesh)
        grid.free()
        self.label(surface, mesh, where)


def on_cylinder(radius, angle, height):
    """Place a label around the z axis, read from outside, centered at an angle."""
    def where(u, v, lift):
        turn = angle + u / radius
        return Vector(((radius + lift) * math.cos(turn), (radius + lift) * math.sin(turn),
                       height + v))
    return where


def up_cylinder(radius, angle, height):
    """Place a label along the z axis, read from outside with the head turned left."""
    def where(u, v, lift):
        turn = angle - v / radius
        return Vector(((radius + lift) * math.cos(turn), (radius + lift) * math.sin(turn),
                       height + u))
    return where


def on_plane(origin, right, up):
    """Place a label on a plane, its lettering running along right."""
    origin, right, up = Vector(origin), Vector(right).normalized(), Vector(up).normalized()
    normal = right.cross(up)
    return lambda u, v, lift: origin + u * right + v * up + lift * normal


def oval(center, across, along_v, steps=24):
    """Return the outline of an ellipse, as (u, v) points."""
    return [(center[0] + across * math.cos(2 * math.pi * i / steps),
             center[1] + along_v * math.sin(2 * math.pi * i / steps)) for i in range(steps)]


def turtle(length):
    """Return a sea turtle seen from above, head toward +v: its body, and its shell."""
    unit = length / 1.9

    def blade(root, lead, end, trail, heel):
        """Return a flipper: out along its leading edge, back along the trailing one."""
        def curve(a, b, c):
            return [((1 - t) ** 2 * a[0] + 2 * t * (1 - t) * b[0] + t * t * c[0],
                     (1 - t) ** 2 * a[1] + 2 * t * (1 - t) * b[1] + t * t * c[1])
                    for t in (i / 8 for i in range(8))]
        return curve(root, lead, end) + curve(end, trail, heel) + [heel]

    flipper = blade((0.28, 0.44), (0.98, 0.80), (1.10, -0.06), (0.72, 0.34), (0.36, 0.06))
    hind = blade((0.22, -0.34), (0.66, -0.52), (0.52, -0.92), (0.32, -0.62), (0.08, -0.58))
    body = [oval((0.0, 0.86), 0.17, 0.23), [(-0.07, -0.58), (0.0, -0.84), (0.07, -0.58)]]
    for side in (1, -1):
        for outline in (flipper, hind):
            points = [(side * u, v) for u, v in outline]
            body.append(points[::-1] if side > 0 else points)

    def scaled(outlines):
        return [[(u * unit, v * unit) for u, v in outline] for outline in outlines]
    return scaled(body), scaled([oval((0.0, 0.0), 0.48, 0.66, 32)])


def rectangle(width, height):
    """Return the outline of a rectangle centered on a beam's axis."""
    return [(-width / 2, -height / 2), (width / 2, -height / 2), (width / 2, height / 2),
            (-width / 2, height / 2)]


def rounded(width, height, radius, steps=6):
    """Return the outline of a rectangle with round corners, centered on a beam's axis."""
    outline = []
    for quarter, (a, b) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        for step in range(steps + 1):
            angle = (quarter + step / steps) * math.pi / 2
            outline.append((a * (width / 2 - radius) + radius * math.cos(angle),
                            b * (height / 2 - radius) + radius * math.sin(angle)))
    return outline


def t_slot(size=0.020, slot=0.006, depth=0.0016):
    """Return the outline of a T-slot extrusion: a square with a groove along each side."""
    h, s = size / 2, slot / 2
    side = [(-h, -h), (-s, -h), (-s, -h + depth), (s, -h + depth), (s, -h)]
    outline = []
    for quarter in range(4):
        turn = Matrix.Rotation(quarter * math.pi / 2, 2)
        outline += [tuple(turn @ Vector(point)) for point in side]
    return outline


def along(axis, at):
    """Return the placement that turns a lathe's z axis onto an axis, at a point."""
    return Matrix.Translation(Vector(at)) @ Vector((0, 0, 1)).rotation_difference(
        Vector(axis).normalized()).to_matrix().to_4x4()


# --- The parts -------------------------------------------------------------
def velodyne_vlp16():
    """Build a Velodyne VLP-16: 103.3 mm across, 71.7 mm tall, the origin under its base."""
    part = Part('velodyne_vlp16')
    radius = 0.05165
    metal = turned_aluminum('housing', (0.74, 0.75, 0.77))
    black = blasted_aluminum('adapter', (0.02, 0.02, 0.022))
    steel = plain('fasteners', (0.62, 0.62, 0.64), 0.28, metal=1.0, bevel=0.0002)
    jacket = rubber('cable')

    def tinted(graph):
        height = graph.xyz()[2]
        return graph.blend(graph.span(height, 0.016, 0.054, 0.0, 1.0),
                           (0.016, 0.006, 0.012), (0.004, 0.004, 0.008))
    window = Surface('window', tinted, 0.05, bevel=0.0)

    # The base, the window the lasers look through, and the cap.
    part.lathe(metal, [(0.044, 0.0), (radius - 0.0012, 0.0), (radius, 0.0012), (radius, 0.0142),
                       (radius - 0.0009, 0.0151), (radius - 0.0009, 0.0158)], segments=96,
               caps=(False, False))
    part.lathe(window, [(radius - 0.0014, 0.0156), (radius - 0.0014, 0.0546)],
               segments=96, caps=(False, False))
    part.lathe(metal, [(radius - 0.0009, 0.0544), (radius - 0.0009, 0.0551), (radius, 0.0560),
                       (radius, 0.0672), (radius - 0.0009, 0.0696), (radius - 0.0030, 0.0711),
                       (radius - 0.0055, 0.0717), (0.0300, 0.0717), (0.0296, 0.0711),
                       (0.0005, 0.0711)], segments=96, caps=(False, True))

    # The connector at the back, and the cable, run down toward the mast.
    back = along((-1, 0, 0), (-radius + 0.001, 0, 0.0078))
    part.lathe(metal, [(0.0078, 0.0), (0.0078, 0.006), (0.0070, 0.0066)], back, segments=32)

    def knurled(graph):
        _, y, z = graph.xyz()
        cut = graph.math('MULTIPLY',
                         graph.math('SINE', graph.math('MULTIPLY', y, 2600.0)),
                         graph.math('SINE', graph.math('MULTIPLY', z, 2600.0)))
        return graph.math('MULTIPLY', cut, 0.00012)
    nut = Surface('connector_nut', (0.58, 0.58, 0.60), 0.32, metal=1.0, height=knurled,
                  bevel=0.0002)
    part.lathe(nut, [(0.0066, 0.0064), (0.0086, 0.0068), (0.0086, 0.0150), (0.0080, 0.0156)],
               back, segments=32)
    elbow = Vector((-radius - 0.0205, 0, 0.0078))
    part.lathe(jacket, [(0.0062, 0.0154), (0.0070, 0.0160), (0.0070, 0.0250), (0.0052, 0.0272)],
               back, segments=24)
    part.lathe(jacket, [(0.0046, -0.030), (0.0058, -0.027), (0.0070, -0.008), (0.0070, 0.004),
                        (0.0052, 0.0066)], Matrix.Translation(elbow), segments=24)
    path = [elbow + Vector((0, 0, -0.028))]
    for step in range(1, 17):
        t = step / 16
        ease = t * t * (3 - 2 * t)
        path.append(Vector((elbow.x + 0.052 * ease, 0.0, elbow.z - 0.028 - 0.085 * t)))
    part.tube(jacket, path, 0.0032, segments=12)

    # What it is bolted to: a plate with a socket for the top of a mast.
    part.lathe(black, [(0.011, -0.040), (0.0150, -0.040), (0.0158, -0.039), (0.0158, -0.0075),
                       (0.0425, -0.0060), (0.0440, -0.0048), (0.0440, 0.0),
                       (radius - 0.0030, 0.0)], segments=64, caps=(True, False))
    for i in range(4):
        angle = math.pi / 4 + i * math.pi / 2
        at = (0.031 * math.cos(angle), 0.031 * math.sin(angle), -0.0064)
        part.lathe(steel, [(0.0034, -0.0030), (0.0040, -0.0024), (0.0040, 0.0)],
                   Matrix.Translation(at), segments=16)
    part.lathe(steel, [(0.0030, 0.0), (0.0030, 0.0030), (0.0024, 0.0036)],
               along((0, 1, 0), (0, 0.0156, -0.024)), segments=16)

    # Lettering: what it is, the laser class, and a serial number on the cap.
    white = plain('lettering', (0.86, 0.86, 0.84), 0.5, bevel=0.0)
    ink = plain('ink', (0.01, 0.01, 0.01), 0.45, bevel=0.0)
    yellow = plain('warning', (0.92, 0.66, 0.02), 0.55, bevel=0.0)
    paper = plain('sticker', (0.88, 0.88, 0.86), 0.6, bevel=0.0)
    part.sticker(ink, 0.0240, 0.0085, on_cylinder(radius, math.radians(28), 0.0075))
    part.text(white, '3D LiDAR', 0.0048, on_cylinder(radius, math.radians(28), 0.0075))
    part.sticker(yellow, 0.0260, 0.0100, on_cylinder(radius, math.radians(-30), 0.0075))
    part.text(ink, 'CLASS 1', 0.0036, on_cylinder(radius, math.radians(-30), 0.0097))
    part.text(ink, 'LASER PRODUCT', 0.0027, on_cylinder(radius, math.radians(-30), 0.0052))
    part.sticker(paper, 0.0220, 0.0070, on_plane((-0.014, 0, 0.0711), (0, -1, 0), (1, 0, 0)),
                 steps=2)
    part.text(ink, 'S/N 260412', 0.0023,
              on_plane((-0.014, 0, 0.0711), (0, -1, 0), (1, 0, 0)))
    return part


def stereolabs_zed2():
    """Build a Stereolabs ZED 2: 175 x 30 x 33 mm, the origin under it, looking along +x."""
    part = Part('stereolabs_zed2')
    half, height, depth, baseline = 0.0875, 0.030, 0.033, 0.120
    body = blasted_aluminum('body', (0.20, 0.21, 0.23), rough=0.40)
    glass = plain('front_glass', (0.006, 0.006, 0.007), 0.04, bevel=0.0002)
    barrel = blasted_aluminum('lens_barrel', (0.015, 0.015, 0.016), rough=0.35)

    def coated(graph):
        _, y, z = graph.xyz()
        across = graph.math('SUBTRACT', graph.math('ABSOLUTE', y), baseline / 2)
        over = graph.math('SUBTRACT', z, height / 2)
        off_axis = graph.math('SQRT', graph.math(
            'ADD', graph.math('MULTIPLY', across, across), graph.math('MULTIPLY', over, over)))
        coating = graph.blend(graph.span(off_axis, 0.0035, 0.0080, 0.0, 1.0),
                              (0.050, 0.008, 0.085), (0.006, 0.030, 0.070))
        return graph.blend(graph.span(off_axis, 0.0010, 0.0040, 0.0, 1.0),
                           (0.002, 0.002, 0.004), coating)
    lens = Surface('lens', coated, 0.02, bevel=0.0)
    led = plain('status_led', (0.05, 0.20, 0.80), 0.2, emit=(0.10, 0.45, 1.0), bevel=0.0)

    def stadium(radius):
        center = half - height / 2
        outline = []
        for side in (1, -1):
            for step in range(17):
                angle = -math.pi / 2 + math.pi * step / 16
                outline.append((side * (center + radius * math.cos(angle)),
                                height / 2 + side * radius * math.sin(angle)))
        return outline

    part.prism(body, stadium(height / 2), -depth / 2, depth / 2 - 0.0015)
    part.prism(glass, stadium(height / 2 - 0.0012), depth / 2 - 0.0016, depth / 2,
               ends=(False, True))
    for side in (1, -1):
        axis = along((1, 0, 0), (depth / 2, side * baseline / 2, height / 2))
        part.lathe(barrel, [(0.0108, -0.0004), (0.0108, 0.0009), (0.0094, 0.0013),
                            (0.0088, 0.0003)], axis, segments=48, caps=(False, False))
        part.lathe(lens, [(0.0088, 0.0003), (0.0070, 0.0013), (0.0045, 0.0020),
                          (0.0020, 0.0023), (0.0004, 0.0024)], axis, segments=48,
                   caps=(False, True))
    part.lathe(led, [(0.0011, -0.0002), (0.0011, 0.0003), (0.0006, 0.0005)],
               along((1, 0, 0), (depth / 2, -0.034, height / 2)), segments=16)
    # The tripod thread under it, and the cable's strain relief at its back.
    steel = plain('thread', (0.60, 0.60, 0.62), 0.3, metal=1.0, bevel=0.0002)
    part.lathe(steel, [(0.0032, 0.0006), (0.0032, -0.0003), (0.0060, -0.0003), (0.0060, 0.0006)],
               segments=24)

    ink = plain('ink', (0.01, 0.01, 0.01), 0.45, bevel=0.0)
    paper = plain('sticker', (0.80, 0.80, 0.78), 0.6, bevel=0.0)
    # A little turtle etched on top, swimming the way the camera looks: the
    # body's own metal a shade lighter and smoother, small and off to a side.
    etched = plain('turtle', (0.25, 0.26, 0.28), 0.30, metal=1.0, bevel=0.0)
    shell = plain('turtle_shell', (0.28, 0.29, 0.31), 0.26, metal=1.0, bevel=0.0)
    body_outlines, shell_outlines = turtle(0.009)
    on_top = on_plane((-0.007, -0.052, height), (0, -1, 0), (1, 0, 0))
    part.shape(etched, body_outlines, on_top)
    part.shape(shell, shell_outlines, on_top, lift=INK + 0.00006)
    behind = on_plane((-depth / 2, 0, height / 2), (0, -1, 0), (0, 0, 1))
    part.sticker(paper, 0.060, 0.014, behind, steps=2)
    part.text(ink, 'BASELINE 120 mm\nS/N 2026-0412   5V 380mA', 0.0033, behind)
    return part


def hydrophone_array():
    """Build a four element hydrophone array on a pole; the origin is the pole's top."""
    part = Part('hydrophone_array')
    pole = 0.012
    plate_bottom, plate_top = 0.036, 0.040   # the plate the flange bolts through
    top, bottom = -0.294, -0.306             # the head; the sensor is between them
    offset = 0.026                           # the elements, at (+-offset, +-offset)
    black = blasted_aluminum('flange', (0.02, 0.02, 0.022))
    steel = plain('fasteners', (0.62, 0.62, 0.64), 0.28, metal=1.0, bevel=0.0002)
    carbon = carbon_fiber('pole', pole)
    sensing = rubber('elements')
    jacket = rubber('cable', (0.85, 0.60, 0.02), rough=0.55)
    nylon = plain('clips', (0.015, 0.015, 0.015), 0.5, bevel=0.0003)
    orange = Surface(
        'head', (0.90, 0.30, 0.03),
        lambda graph: graph.span(graph.noise(GRAIN, 2.0), 0.3, 0.7, 0.44, 0.58),
        height=lambda graph: graph.math('MULTIPLY', graph.math(
            'SINE', graph.math('MULTIPLY', graph.xyz()[2], 2 * math.pi / 0.0012)), 0.00002))

    # The flange: a boss under the plate and a disc over it, bolted through.
    part.lathe(black, [(pole + 0.0005, 0.004), (pole + 0.0012, 0.0045), (pole + 0.0012, 0.0150),
                       (0.0160, 0.0175), (0.0160, plate_bottom)], segments=48)
    part.lathe(black, [(0.0160, plate_top), (0.0160, plate_top + 0.0038),
                       (0.0150, plate_top + 0.0048), (0.0005, plate_top + 0.0048)], segments=48)
    for i in range(3):
        angle = 2 * math.pi * (i + 0.5) / 3
        head = plate_top + 0.0048
        part.lathe(steel, [(0.0029, head), (0.0029, head + 0.0030), (0.0025, head + 0.0034),
                           (0.0015, head + 0.0034), (0.0015, head + 0.0014),
                           (0.0003, head + 0.0014)],
                   Matrix.Translation((0.0105 * math.cos(angle), 0.0105 * math.sin(angle), 0)),
                   segments=16)

    # The pole, a carbon tube, and the head it carries.
    part.lathe(carbon, [(pole, top + 0.004), (pole, 0.0045)], segments=48,
               caps=(False, False))
    part.lathe(orange, [(pole + 0.0008, top + 0.024), (0.0190, top + 0.022), (0.0200, top + 0.003),
                        (0.0230, top), (0.0470, top), (0.0500, top - 0.003),
                        (0.0500, bottom + 0.003), (0.0470, bottom), (0.0005, bottom)],
               segments=64)

    # The elements: a boss, a steel stem and a rubber body with a round tip.
    body, tip = 0.0068, bottom - 0.012 - 0.034
    profile = [(0.0046, bottom - 0.0118), (body, bottom - 0.0135),
               (body, bottom - 0.0200), (body - 0.0007, bottom - 0.0206),
               (body, bottom - 0.0212)]
    for step in range(8, -1, -1):
        angle = step / 8 * math.pi / 2
        profile.append((max(body * math.sin(angle), 0.0004),
                        tip + body - body * math.cos(angle)))
    for x in (-offset, offset):
        for y in (-offset, offset):
            at = Matrix.Translation((x, y, 0))
            part.lathe(orange, [(0.0100, bottom + 0.0002), (0.0100, bottom - 0.0030),
                                (0.0085, bottom - 0.0040)], at, segments=24)
            part.lathe(steel, [(0.0046, bottom - 0.0038), (0.0046, bottom - 0.0120)], at,
                       segments=20)
            part.lathe(sensing, list(reversed(profile)), at, segments=20)

    # The cable: out of a gland on the head, wound up the pole, clipped to it.
    gland = Vector((-0.033, 0, top))
    part.lathe(black, [(0.0062, 0.0), (0.0062, 0.0050), (0.0048, 0.0060), (0.0048, 0.0090)],
               Matrix.Translation(gland), segments=6)
    reach, turns, start, end = pole + 0.0034, 1.25, top + 0.045, 0.012
    path = [gland + Vector((0, 0, 0.008))]
    for step in range(1, 9):
        t = step / 8
        ease = t * t * (3 - 2 * t)
        path.append(Vector((gland.x + (gland.x + reach) * -ease, 0,
                            top + 0.008 + (start - top - 0.008) * t)))
    winding = []
    for step in range(1, 81):
        t = step / 80
        angle = math.pi + 2 * math.pi * turns * t
        winding.append((angle, start + (end - start) * t))
        path.append(Vector((reach * math.cos(angle), reach * math.sin(angle),
                            start + (end - start) * t)))
    part.tube(jacket, path, 0.0032, segments=10)
    wide = (pole + reach + 0.0032) / 2
    for index in (8, 40, 72):
        angle, at = winding[index]
        shift = reach + 0.0032 - wide
        part.lathe(nylon, [(wide - 0.0006, -0.0045), (wide + 0.0006, -0.0037),
                           (wide + 0.0006, 0.0037), (wide - 0.0006, 0.0045)],
                   Matrix.Translation((shift * math.cos(angle), shift * math.sin(angle), at)),
                   segments=32)

    white = plain('lettering', (0.86, 0.86, 0.84), 0.5, bevel=0.0)
    part.text(white, 'HYDROPHONE ARRAY', 0.0056, up_cylinder(pole, 0.0, -0.075))
    for number, (x, y) in enumerate(((offset, offset), (offset, -offset), (-offset, -offset),
                                     (-offset, offset)), start=1):
        scale = 0.036 / offset
        part.text(white, str(number), 0.0070,
                  on_plane((x * scale, y * scale, top), (0, -1, 0), (1, 0, 0)))
    part.text(white, 'FWD', 0.0050, on_plane((0.036, 0, top), (0, -1, 0), (1, 0, 0)))
    return part


def ouster_os0_128():
    """Build an Ouster OS0: 87 mm across, 74.5 mm tall with its cap, the origin under its base."""
    part = Part('ouster_os0_128')
    radius, top = 0.0435, 0.0745
    dark = blasted_aluminum('housing', (0.045, 0.047, 0.052), 0.40)
    steel = plain('fasteners', (0.55, 0.55, 0.57), 0.30, metal=1.0, bevel=0.0002)
    jacket = rubber('cable')

    def tinted(graph):
        height = graph.xyz()[2]
        return graph.blend(graph.span(height, 0.023, 0.050, 0.0, 1.0),
                           (0.010, 0.012, 0.020), (0.003, 0.003, 0.006))
    window = Surface('window', tinted, 0.04, bevel=0.0)

    # The base, a heat sink finned all around; the window; and the cap.
    part.lathe(dark, [(radius - 0.0050, 0.0), (radius - 0.0010, 0.0)], segments=96,
               caps=(True, False))
    part.fluted(dark, [(radius - 0.0010, 0.0), (radius, 0.0010), (radius, 0.0030),
                       (radius, 0.0190), (radius, 0.0215), (radius - 0.0010, 0.0230)],
                48, 0.0024, (0.0025, 0.0195))
    part.lathe(window, [(radius - 0.0013, 0.0228), (radius - 0.0013, 0.0506)],
               segments=96, caps=(False, False))
    part.lathe(dark, [(radius - 0.0010, 0.0504), (radius, 0.0516), (radius, 0.0600),
                      (radius - 0.0015, 0.0625), (radius - 0.0040, 0.0635), (0.0005, 0.0635)],
               segments=96, caps=(False, True))
    # The thermal cap: fins out from a hub.
    hub = 0.0130
    part.lathe(dark, [(hub, 0.0633), (hub, top - 0.0006), (hub - 0.0006, top), (0.0005, top)],
               segments=48, caps=(False, True))
    for i in range(24):
        angle = 2 * math.pi * (i + 0.5) / 24
        out = Vector((math.cos(angle), math.sin(angle), 0.0))
        part.beam(dark, [(-0.0009, 0.0), (0.0009, 0.0), (0.0007, 0.0105), (-0.0007, 0.0105)],
                  (hub - 0.0005) * out + Vector((0, 0, 0.0633)),
                  (radius - 0.0045) * out + Vector((0, 0, 0.0633)), ends=(False, True))
    # Where the front is: a mark on the cap's edge.
    part.box(steel, (radius - 0.0002, -0.0012, 0.0530), (radius + 0.0003, 0.0012, 0.0590))

    # The connector at the back, and its cable, down through what it stands on.
    back = along((-1, 0, 0), (-radius + 0.001, 0, 0.0115))
    part.lathe(steel, [(0.0072, 0.0), (0.0072, 0.0070), (0.0064, 0.0078)], back, segments=32)
    part.lathe(jacket, [(0.0058, 0.0076), (0.0066, 0.0082), (0.0066, 0.0200), (0.0050, 0.0222)],
               back, segments=24)
    elbow = Vector((-radius - 0.0150, 0, 0.0115))
    part.lathe(jacket, [(0.0034, -0.0115), (0.0034, -0.0060), (0.0062, -0.0030),
                        (0.0066, 0.0040), (0.0050, 0.0062)], Matrix.Translation(elbow),
               segments=24, caps=(False, True))

    # Lettering: the laser class on the cap, and a little turtle etched on the hub.
    ink = plain('ink', (0.01, 0.01, 0.01), 0.45, bevel=0.0)
    yellow = plain('warning', (0.92, 0.66, 0.02), 0.55, bevel=0.0)
    part.sticker(yellow, 0.0300, 0.0060, on_cylinder(radius, math.radians(-35), 0.0558))
    part.text(ink, 'CLASS 1 LASER PRODUCT', 0.0019, on_cylinder(radius, math.radians(-35), 0.0558))
    etched = plain('turtle', (0.060, 0.062, 0.068), 0.32, metal=1.0, bevel=0.0)
    shell = plain('turtle_shell', (0.072, 0.075, 0.082), 0.28, metal=1.0, bevel=0.0)
    body_outlines, shell_outlines = turtle(0.009)
    on_hub = on_plane((0, 0, top), (0, -1, 0), (1, 0, 0))
    part.shape(etched, body_outlines, on_hub)
    part.shape(shell, shell_outlines, on_hub, lift=INK + 0.00006)
    return part


def sensor_tower():
    """
    Build a sensor tower of 20 mm T-slot extrusion for a small catamaran's crossbars.

    The origin is on top of the crossbars, midway between them; they run 597 mm
    apart. A lidar stands on the deck, 304 mm up and 70 mm ahead, a camera on
    the shelf, 113 mm up and 250 mm ahead, and a box of electronics on the two
    low beams, 20 mm up and 90 mm behind.
    """
    part = Part('sensor_tower')
    alu = blasted_aluminum('extrusion', (0.70, 0.71, 0.73), 0.38)
    black = blasted_aluminum('plate', (0.02, 0.02, 0.022), 0.45)
    plastic = plain('plastic', (0.018, 0.018, 0.02), 0.62)
    steel = plain('fasteners', (0.62, 0.62, 0.64), 0.28, metal=1.0, bevel=0.0002)
    jacket = rubber('cable')
    slot = t_slot()
    half, rail, bars = 0.010, 0.180, 0.2985
    front, rear, shelf, deck = 0.160, -0.020, 0.250, 0.300

    def bolt(at, axis=(0, 0, 1)):
        part.lathe(steel, [(0.0034, 0.0), (0.0034, 0.0026), (0.0028, 0.0032)], along(axis, at),
                   segments=16, caps=(False, True))

    def cap(at, axis):
        part.lathe(plastic, [(0.0135, 0.0), (0.0135, 0.0020), (0.0120, 0.0030)],
                   along(axis, at) @ Matrix.Rotation(math.pi / 4, 4, 'Z'), segments=4,
                   caps=(False, True))

    def gusset(corner, run, rise):
        """Brace a corner with a bracket whose legs run 20 mm along run and rise."""
        run, rise = Vector(run), Vector(rise)
        across = run.cross(rise).normalized()
        corner = Vector(corner)
        part.beam(black, [(0.0, 0.0), (0.020, 0.0), (0.020, 0.003), (0.003, 0.020), (0.0, 0.020)],
                  corner - 0.008 * across, corner + 0.008 * across, up=rise)
        bolt(corner + 0.012 * run + 0.003 * rise, rise)
        bolt(corner + 0.012 * rise + 0.003 * run, run)

    for side in (1, -1):
        y = side * rail
        # A rail from crossbar to crossbar, clamped around each.
        part.beam(alu, slot, (-0.330, y, half), (0.330, y, half))
        cap((0.330, y, half), (1, 0, 0))
        cap((-0.330, y, half), (-1, 0, 0))
        for x in (bars, -bars):
            part.box(black, (x - 0.0185, y - 0.020, -0.036), (x + 0.0185, y + 0.020, 0.0))
            for offset in (0.0155, -0.0155):
                bolt((x, y + offset, 0.0))
        # The uprights that carry the deck, braced aft, and the post of the shelf.
        for x in (front, rear):
            part.beam(alu, slot, (x, y, 2 * half), (x, y, deck), up=(1, 0, 0))
            cap((x, y, deck), (0, 0, 1))
            gusset((x + half, y, 2 * half), (1, 0, 0), (0, 0, 1))
            gusset((x - half, y, 2 * half), (-1, 0, 0), (0, 0, 1))
            gusset((x, y - side * half, deck - 2 * half), (0, -side, 0), (0, 0, -1))
        part.beam(alu, rectangle(0.015, 0.015), (rear - 0.190, y, 2 * half), (rear, y, 0.205),
                  up=(0, 1, 0))
        part.beam(alu, slot, (shelf, y, 2 * half), (shelf, y, 0.110), up=(1, 0, 0))
        cap((shelf, y, 0.110), (0, 0, 1))
        gusset((shelf - half, y, 2 * half), (-1, 0, 0), (0, 0, 1))
        gusset((shelf, y - side * half, 0.090), (0, -side, 0), (0, 0, -1))

    # The beams across: two under the deck, one under the shelf, and the two
    # a box of electronics stands on.
    for x, z in ((front, deck - half), (rear, deck - half), (shelf, 0.100), (-0.230, half),
                 (0.050, half)):
        part.beam(alu, slot, (x, -rail + half, z), (x, rail - half, z))
    # The deck the lidar stands on, with the hole its cable goes down, and the shelf.
    part.box(black, (-0.035, -0.075, deck), (0.175, 0.075, deck + 0.004))
    for x in (rear, front):
        for y in (0.060, -0.060):
            bolt((x, y, deck + 0.004))
    part.lathe(plastic, [(0.0052, 0.0), (0.0090, 0.0), (0.0090, 0.0012), (0.0052, 0.0020)],
               Matrix.Translation((0.0115, 0.0, deck + 0.004)), segments=24,
               caps=(False, False))
    part.box(black, (shelf - 0.025, -0.045, 0.110), (shelf + 0.025, 0.045, 0.113))
    for y in (0.034, -0.034):
        bolt((shelf, y, 0.113))

    # The lidar's cable, from under the deck to its interface box on an upright.
    part.box(plastic, (rear + half, -rail - 0.030, 0.060),
             (rear + half + 0.036, -rail + 0.030, 0.150))
    gland = Vector((rear + half + 0.018, -rail, 0.150))
    part.lathe(steel, [(0.0060, 0.0), (0.0060, 0.0070), (0.0045, 0.0090)],
               Matrix.Translation(gland), segments=6, caps=(False, True))
    start = Vector((0.0115, 0.0, deck))
    path = [start, start + Vector((0, 0, -0.012))]
    for step in range(1, 9):
        t = step / 8
        path.append(Vector((start.x + (gland.x - start.x) * t, -0.020 * math.sin(math.pi * t / 2)
                            - (rail - 0.020) * t * t, deck - 0.012 - 0.016 * t)))
    for step in range(1, 9):
        t = step / 8
        path.append(Vector((gland.x, -rail, deck - 0.028 - (deck - 0.186) * t)))
    part.tube(jacket, path, 0.0034, segments=12)
    for z in (0.200, 0.250):
        part.box(plastic, (rear + half, -rail - 0.006, z - 0.004),
                 (rear + half + 0.024, -rail + 0.006, z + 0.004))

    # The light tower every boat on a course carries: red over amber over green.
    post = Vector((-0.300, rail, 2 * half))
    part.lathe(plastic, [(0.0140, 0.0), (0.0140, 0.0200), (0.0075, 0.0240), (0.0075, 0.0900),
                         (0.0200, 0.0940), (0.0200, 0.1000)], Matrix.Translation(post),
               segments=32, caps=(False, False))

    def ribbed(graph):
        return graph.math('MULTIPLY', graph.math('SINE', graph.math(
            'MULTIPLY', graph.xyz()[2], 2 * math.pi / 0.004)), 0.00025)
    for i, color in enumerate(((0.02, 0.42, 0.06), (0.85, 0.42, 0.02), (0.62, 0.03, 0.02))):
        lens = Surface(f'lens_{i}', color, 0.18, height=ribbed, bevel=0.0)
        low = 0.1000 + i * 0.0300
        part.lathe(lens, [(0.0195, low), (0.0195, low + 0.0280)], Matrix.Translation(post),
                   segments=32, caps=(False, False))
        part.lathe(plastic, [(0.0200, low + 0.0278), (0.0200, low + 0.0302)],
                   Matrix.Translation(post), segments=32, caps=(False, False))
    part.lathe(plastic, [(0.0200, 0.1900), (0.0200, 0.1960), (0.0170, 0.2000), (0.0005, 0.2000)],
               Matrix.Translation(post), segments=32, caps=(False, True))
    return part


def electronics_box():
    """Build a rugged case for a boat's computers: 270 by 246 by 124 mm, the origin under it."""
    part = Part('electronics_box')
    length, width, seam, top = 0.270, 0.246, 0.076, 0.124
    shell = Surface(
        'shell', (0.74, 0.47, 0.02),
        lambda graph: graph.span(graph.noise(GRAIN, 2.0), 0.3, 0.7, 0.46, 0.58),
        height=lambda graph: graph.math('MULTIPLY', graph.noise(GRAIN, 1.0), 0.00003),
        bevel=0.0012)
    black = plain('hardware', (0.018, 0.018, 0.02), 0.55)
    steel = plain('fasteners', (0.62, 0.62, 0.64), 0.28, metal=1.0, bevel=0.0002)
    jacket = rubber('cable')

    def ring(low, high, grow=0.0, ends=(False, False)):
        part.beam(shell, rounded(width + 2 * grow, length + 2 * grow, 0.022 + grow),
                  (0, 0, low), (0, 0, high), up=(1, 0, 0), ends=ends)

    # The tub, the lips where it closes on its seal, and the lid with its ribs.
    ring(0.004, seam - 0.006, ends=(True, False))
    ring(seam - 0.006, seam - 0.001, 0.004, ends=(True, True))
    part.beam(black, rounded(width + 0.002, length + 0.002, 0.023), (0, 0, seam - 0.001),
              (0, 0, seam + 0.001), up=(1, 0, 0), ends=(False, False))
    ring(seam + 0.001, seam + 0.006, 0.004, ends=(True, True))
    ring(seam + 0.006, top - 0.004, ends=(False, True))
    for y in (-0.072, -0.024, 0.024, 0.072):
        part.beam(shell, [(-0.011, 0.0), (0.011, 0.0), (0.008, 0.004), (-0.008, 0.004)],
                  (-length / 2 + 0.030, y, top - 0.004), (length / 2 - 0.030, y, top - 0.004),
                  ends=(True, True))
    for x in (-0.095, 0.095):
        for y in (-0.085, 0.085):
            part.box(black, (x - 0.014, y - 0.010, 0.0), (x + 0.014, y + 0.010, 0.004))

    # To port: two latches and the handle between them. To starboard: the hinges.
    side = width / 2
    for x in (-0.085, 0.085):
        part.box(black, (x - 0.019, side + 0.003, seam - 0.024),
                 (x + 0.019, side + 0.011, seam + 0.022))
        part.box(black, (x - 0.015, side + 0.011, seam - 0.020),
                 (x + 0.015, side + 0.014, seam + 0.004))
        part.lathe(steel, [(0.0022, -0.021), (0.0022, 0.021)],
                   along((1, 0, 0), (x, side + 0.008, seam + 0.016)), segments=12)
        part.box(black, (x - 0.016, -side - 0.009, seam - 0.010),
                 (x + 0.016, -side - 0.003, seam + 0.010))
        part.lathe(steel, [(0.0020, -0.018), (0.0020, 0.018)],
                   along((1, 0, 0), (x, -side - 0.009, seam)), segments=12)
    grip = [(-0.045, side + 0.004, seam - 0.014), (-0.045, side + 0.022, seam - 0.016),
            (-0.040, side + 0.028, seam - 0.017), (0.040, side + 0.028, seam - 0.017),
            (0.045, side + 0.022, seam - 0.016), (0.045, side + 0.004, seam - 0.014)]
    part.tube(black, grip, 0.0058, segments=12)
    # The valve that lets the pressure out, on the front.
    part.lathe(black, [(0.0090, 0.0), (0.0090, 0.0030), (0.0060, 0.0045)],
               along((1, 0, 0), (length / 2, 0.070, 0.040)), segments=20, caps=(False, True))

    # Aft, the glands the cables leave through, down to what the case stands on.
    for y, thick in ((-0.060, 0.0036), (-0.020, 0.0030), (0.020, 0.0030), (0.060, 0.0042)):
        out = along((-1, 0, 0), (-length / 2, y, 0.042))
        part.lathe(steel, [(0.0085, 0.0), (0.0085, 0.0050), (0.0070, 0.0056)], out, segments=6,
                   caps=(False, False))
        part.lathe(black, [(0.0066, 0.0054), (0.0066, 0.0130), (thick + 0.0008, 0.0160)], out,
                   segments=16, caps=(False, False))
        start = Vector((-length / 2 - 0.0150, y, 0.042))
        path = [start]
        for step in range(1, 11):
            t = step / 10
            path.append(start + Vector((-0.020 * math.sin(math.pi * t / 2), 0.0,
                                        -0.042 * (1 - math.cos(math.pi * t / 2)))))
        part.tube(jacket, path, thick, segments=10)

    # What is inside, said once on the lid.
    white = plain('lettering', (0.90, 0.90, 0.88), 0.5, bevel=0.0)
    ink = plain('ink', (0.01, 0.01, 0.01), 0.45, bevel=0.0)
    on_lid = on_plane((0.0, 0.0, top - 0.004), (1, 0, 0), (0, 1, 0))
    part.sticker(white, 0.0700, 0.0180, on_lid)
    part.text(ink, 'COMPUTE', 0.0105, on_lid)
    return part


PARTS = {
    'velodyne_vlp16': velodyne_vlp16,
    'stereolabs_zed2': stereolabs_zed2,
    'hydrophone_array': hydrophone_array,
    'ouster_os0_128': ouster_os0_128,
    'sensor_tower': sensor_tower,
    'electronics_box': electronics_box,
}


# --- Baking and export -----------------------------------------------------
def use_gpu(scene):
    """Render with the GPU when Cycles finds one."""
    scene.render.engine = 'CYCLES'
    preferences = bpy.context.preferences.addons['cycles'].preferences
    for kind in ('OPTIX', 'CUDA'):
        try:
            preferences.compute_device_type = kind
        except TypeError:
            continue
        preferences.get_devices()
        if any(device.type == kind for device in preferences.devices):
            for device in preferences.devices:
                device.use = device.type == kind
            scene.cycles.device = 'GPU'
            return


def mesh_object(name, bm):
    """Make an object from a bmesh: triangles, smooth with sharp edges."""
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-7)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bmesh.ops.triangulate(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new(f'{name}_mesh')
    bm.to_mesh(mesh)
    for polygon in mesh.polygons:
        polygon.use_smooth = True
    mesh.set_sharp_from_angle(angle=math.radians(35))
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    return obj


def select(active, others=()):
    """Select some objects and make one of them the active one."""
    bpy.ops.object.select_all(action='DESELECT')
    for obj in (*others, active):
        obj.select_set(True)
    bpy.context.view_layer.objects.active = active


def pixels(image):
    """Return an image's pixels as rows of RGBA."""
    values = numpy.empty(image.size[0] * image.size[1] * 4, dtype=numpy.float32)
    image.pixels.foreach_get(values)
    return values.reshape(image.size[1], image.size[0], 4)


def new_image(name, size, color):
    """Make an 8 bit image: sRGB for a color, linear for anything else."""
    image = bpy.data.images.new(name, size, size, alpha=False, is_data=not color)
    image.colorspace_settings.name = 'sRGB' if color else 'Non-Color'
    return image


def bake(part, size, samples):
    """Bake a part's surfaces and labels into the textures of its one material."""
    scene = bpy.context.scene
    source = mesh_object('source', part.bm.copy())
    for surface in part.surfaces:
        source.data.materials.append(surface.material)
    target = mesh_object(part.name, part.bm)
    part.bm.free()

    select(target)
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.uv.smart_project(angle_limit=math.radians(66), island_margin=0.004)
    bpy.ops.object.mode_set(mode='OBJECT')

    # The material the bake writes through: the image of its active node.
    canvas = bpy.data.materials.new('canvas')
    canvas.use_nodes = True
    picture = canvas.node_tree.nodes.new('ShaderNodeTexImage')
    canvas.node_tree.nodes.active = picture
    target.data.materials.append(canvas)
    for polygon in target.data.polygons:
        polygon.material_index = 0

    def run(kind, name, color, show, count):
        image = new_image(f'{part.name}_{name}', size, color)
        picture.image = image
        for surface in Surface.made:
            surface.show(show)
        scene.cycles.samples = count
        select(target, [source, *part.labels])
        bpy.ops.object.bake(type=kind, use_selected_to_active=True, cage_extrusion=CAGE,
                            max_ray_distance=4 * CAGE, margin=max(4, size // 128),
                            use_clear=True, normal_space='TANGENT')
        return image

    base = run('EMIT', 'base_color', True, 'color', 4)
    rough = pixels(run('EMIT', 'roughness', False, 'rough', 4))
    metal = pixels(run('EMIT', 'metalness', False, 'metal', 4))
    glow = run('EMIT', 'emissive', True, 'emit', 4)
    normal = run('NORMAL', 'normal', False, 'shader', 16)
    scene.world.light_settings.distance = 0.03
    shade = pixels(run('AO', 'occlusion', False, 'shader', samples))

    # glTF packs occlusion, roughness and metalness into red, green and blue.
    # At half the size: neither consumer gives these maps mipmaps, so a
    # smaller one shimmers less, and the averaging takes the bake's noise out.
    small = size // 2
    packed = new_image(f'{part.name}_orm', small, False)
    values = numpy.ones((size, size, 4), dtype=numpy.float32)
    values[..., 0] = numpy.clip(0.25 + 0.75 * shade[..., 0], 0, 1)
    values[..., 1] = numpy.clip(rough[..., 0], 0.03, 1)
    values[..., 2] = metal[..., 0]
    values = values.reshape(small, 2, small, 2, 4).mean(axis=(1, 3))
    values[..., 2] = (values[..., 2] > 0.5).astype(numpy.float32)
    packed.pixels.foreach_set(values.ravel())
    lit = pixels(glow)[..., :3].max() > 0.02
    for image in (base, normal, packed, glow):
        image.pack()

    material = bpy.data.materials.new(part.name)
    material.use_nodes = True
    tree = material.node_tree
    shader = tree.nodes['Principled BSDF']

    def texture(image):
        node = tree.nodes.new('ShaderNodeTexImage')
        node.image = image
        return node

    tree.links.new(texture(base).outputs['Color'], shader.inputs['Base Color'])
    split = tree.nodes.new('ShaderNodeSeparateColor')
    tree.links.new(texture(packed).outputs['Color'], split.inputs[0])
    tree.links.new(split.outputs[1], shader.inputs['Roughness'])
    tree.links.new(split.outputs[2], shader.inputs['Metallic'])
    bend = tree.nodes.new('ShaderNodeNormalMap')
    tree.links.new(texture(normal).outputs['Color'], bend.inputs['Color'])
    tree.links.new(bend.outputs[0], shader.inputs['Normal'])
    if lit:
        tree.links.new(texture(glow).outputs['Color'], shader.inputs['Emission Color'])
        shader.inputs['Emission Strength'].default_value = 1.0
    # The exporter reads occlusion from a group of this name.
    group = bpy.data.node_groups.get('glTF Material Output') or bpy.data.node_groups.new(
        'glTF Material Output', 'ShaderNodeTree')
    if not group.interface.items_tree:
        group.interface.new_socket('Occlusion', in_out='INPUT', socket_type='NodeSocketFloat')
    occlusion = tree.nodes.new('ShaderNodeGroup')
    occlusion.node_tree = group
    tree.links.new(split.outputs[0], occlusion.inputs['Occlusion'])

    target.data.materials.clear()
    target.data.materials.append(material)
    for obj in (source, *part.labels):
        bpy.data.objects.remove(obj)
    return target


def set_metallic_factor(path, factor):
    """State the factor the metalness map is multiplied by; the exporter writes none."""
    with open(path, 'rb') as file:
        data = file.read()
    length = struct.unpack('<I', data[12:16])[0]
    gltf = json.loads(data[20:20 + length])
    for material in gltf['materials']:
        material['pbrMetallicRoughness']['metallicFactor'] = factor
    text = json.dumps(gltf, separators=(',', ':')).encode()
    text += b' ' * (-len(text) % 4)
    rest = data[20 + length:]
    with open(path, 'wb') as file:
        file.write(data[:8] + struct.pack('<I', 20 + len(text) + len(rest)))
        file.write(struct.pack('<I', len(text)) + data[16:20] + text + rest)


def export(obj, models):
    """Turn the part's front to Blender's and write <name>/meshes/<name>_visual.glb."""
    name = obj.name
    obj.data.transform(Matrix.Rotation(-math.pi / 2, 4, 'Z'))
    directory = os.path.join(models, name, 'meshes')
    os.makedirs(directory, exist_ok=True)
    path = os.path.join(directory, f'{name}_visual.glb')
    select(obj)
    bpy.ops.export_scene.gltf(
        filepath=path, export_format='GLB', export_yup=True, use_selection=True,
        export_apply=True, export_texcoords=True, export_normals=True, export_tangents=True,
        export_materials='EXPORT', export_cameras=False, export_lights=False,
        export_draco_mesh_compression_enable=False, export_animations=False,
        export_copyright=COPYRIGHT)
    set_metallic_factor(path, METALLIC)
    print(f'{path}: {len(obj.data.polygons)} triangles, {os.path.getsize(path) // 1024} kB')


def main():
    """Build the parts the arguments after the two dashes ask for."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('models', help='the models directory of kai_gazebo')
    parser.add_argument('--only', choices=sorted(PARTS), help='build this part alone')
    parser.add_argument('--size', type=int, default=2048, help='the side of a texture, pixels')
    parser.add_argument('--samples', type=int, default=64, help='rays per pixel of occlusion')
    args = parser.parse_args(sys.argv[sys.argv.index('--') + 1:])
    scene = bpy.context.scene
    use_gpu(scene)
    scene.world = scene.world or bpy.data.worlds.new('world')
    for name, build in PARTS.items():
        if args.only in (None, name):
            for stale in list(bpy.data.objects):
                bpy.data.objects.remove(stale)
            Surface.made.clear()
            export(bake(build(), args.size, args.samples), args.models)


if __name__ == '__main__':
    main()
