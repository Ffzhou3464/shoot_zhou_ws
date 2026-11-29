#!/bin/bash

WORKSPACE_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

echo "========================================"
echo "  ROS Workspace Permission Setup Tool"
echo "========================================"
echo "Workspace: $WORKSPACE_DIR"
echo ""

echo "[1/4] Adding execute permissions to shell scripts..."
find "$WORKSPACE_DIR" -name "*.sh" -type f -exec chmod +x {} \;
echo "      Done!"

echo "[2/4] Adding execute permissions to Python scripts..."
find "$WORKSPACE_DIR" -name "*.py" -type f -exec chmod +x {} \;
echo "      Done!"

echo "[3/3] Adding execute permissions to launch files..."
find "$WORKSPACE_DIR" -name "*.launch" -type f -exec chmod +x {} \;
echo "      Done!"

echo ""
echo "========================================"
echo "  Permission setup completed successfully!"
echo "========================================"
echo ""
