#!/bin/sh
# bakes all sections, two at a time: bake.sh <outdir>
D=$(dirname "$0"); printf '%s\n' cutA,cutB station,bridge tunnel,portalIn viaduct,portalOut | xargs -P 2 -I{} sh -c "blender -b -t 4 --python-exit-code 3 --python $D/world.py -- $1 bake {} > /tmp/w/bake_{}.log 2>&1"
