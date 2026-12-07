#!/usr/bin/env python3
# Copyright 2026 Yadunund Vijay
# SPDX-License-Identifier: Apache-2.0
"""Writes a demo's viewer layout to a Rerun blueprint file.

Usage: demo_blueprint.py {manipulation,mobile} <output.rbl>
"""

import sys

import rerun as rr
import rerun.blueprint as rrb

APPLICATION_ID = 'rerun_ros_bridge_demo'
# The URDF importer logs primitive shapes without a fill mode, which Rerun draws as
# translucent wireframes; robot links read better solid.
SOLID = [rr.Boxes3D.from_fields(fill_mode='solid'), rr.Cylinders3D.from_fields(fill_mode='solid')]


def manipulation() -> rrb.Blueprint:
    world = rrb.Spatial3DView(
        name='Cell',
        origin='/',
        contents=['/robot/**', '/world/**', '/tf/**', '/scene_camera/rgb/**',
                  '/wrist_camera/rgb/**'],
        spatial_information=rrb.archetypes.SpatialInformation(target_frame='world'),
        eye_controls=rrb.EyeControls3D(
            position=(1.05, -0.75, 0.62), look_target=(0.28, 0.10, 0.08), eye_up=(0.0, 0.0, 1.0)),
        defaults=SOLID,
    )
    cameras = rrb.Grid(
        rrb.Spatial2DView(name='Wrist camera', origin='/wrist_camera/rgb'),
        rrb.Spatial2DView(name='Wrist depth', origin='/wrist_camera/depth'),
        rrb.Spatial2DView(name='Scene camera', origin='/scene_camera/rgb'),
        rrb.Spatial2DView(name='Scene depth', origin='/scene_camera/depth'),
        grid_columns=2,
    )
    return rrb.Blueprint(
        rrb.Horizontal(
            world,
            rrb.Vertical(
                cameras,
                rrb.TimeSeriesView(name='Joints', origin='/joints'),
                rrb.TextDocumentView(name='Task', origin='/task'),
                row_shares=[5, 3, 2],
            ),
            column_shares=[5, 3],
        ),
        rrb.BlueprintPanel(state='collapsed'),
        rrb.SelectionPanel(state='collapsed'),
        rrb.TimePanel(state='collapsed'),
    )


def mobile() -> rrb.Blueprint:
    world = rrb.Spatial3DView(
        name='World',
        origin='/',
        contents=['/robot/**', '/world/**', '/camera/rgb/**', '/tf/**'],
        spatial_information=rrb.archetypes.SpatialInformation(target_frame='map'),
        eye_controls=rrb.EyeControls3D(
            position=(6.0, -4.5, 10.0), look_target=(6.0, 3.4, 0.0), eye_up=(0.0, 0.0, 1.0)),
        defaults=SOLID,
    )
    return rrb.Blueprint(
        rrb.Horizontal(
            world,
            rrb.Vertical(
                rrb.Spatial2DView(name='Camera', origin='/camera/rgb'),
                rrb.Spatial2DView(name='Depth', origin='/camera/depth'),
                rrb.TimeSeriesView(name='Camera pan', origin='/joints/camera_pan_joint'),
                rrb.TextDocumentView(name='Diagnostics', origin='/diagnostics'),
                row_shares=[3, 3, 2, 2],
            ),
            column_shares=[5, 2],
        ),
        rrb.BlueprintPanel(state='collapsed'),
        rrb.SelectionPanel(state='collapsed'),
        rrb.TimePanel(state='collapsed'),
    )


BLUEPRINTS = {'manipulation': manipulation, 'mobile': mobile}

if __name__ == '__main__':
    if len(sys.argv) != 3 or sys.argv[1] not in BLUEPRINTS:
        sys.exit(__doc__)
    BLUEPRINTS[sys.argv[1]]().save(APPLICATION_ID, sys.argv[2])
