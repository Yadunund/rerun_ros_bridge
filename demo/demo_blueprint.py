#!/usr/bin/env python3
# Copyright 2026 Yadunund Vijay
# SPDX-License-Identifier: Apache-2.0
"""Writes the demo's viewer layout to a Rerun blueprint file.

Usage: demo_blueprint.py <output.rbl>
"""

import sys

import rerun.blueprint as rrb

APPLICATION_ID = 'rerun_ros_bridge_demo'


def blueprint() -> rrb.Blueprint:
    world = rrb.Spatial3DView(
        name='World',
        origin='/',
        contents=['/robot/**', '/world/**', '/camera/rgb/**', '/tf/**'],
        spatial_information=rrb.archetypes.SpatialInformation(target_frame='map'),
        eye_controls=rrb.EyeControls3D(
            position=(6.0, -4.5, 10.0), look_target=(6.0, 3.4, 0.0), eye_up=(0.0, 0.0, 1.0)),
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


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    blueprint().save(APPLICATION_ID, sys.argv[1])
