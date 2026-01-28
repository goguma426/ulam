#!/bin/bash
set -e

source /opt/ros/jazzy/setup.bash
source $INSTALL_DIR_CORE/setup.bash
source $INSTALL_DIR_BASE/setup.bash
source $INSTALL_DIR_APPS/setup.bash

# Execute the command passed into this entrypoint
exec "$@"