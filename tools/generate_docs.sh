#!/bin/bash
# Documentation generation script for Autopilot System
# This script generates Doxygen documentation and certification reports

# Exit on error
set -e

# Change to project root directory
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"
cd "$SCRIPT_DIR/.."

# Colors for console output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[0;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

# Print header
echo -e "${BLUE}==========================================${NC}"
echo -e "${BLUE}Autopilot System Documentation Generator${NC}"
echo -e "${BLUE}==========================================${NC}"

# Check if Doxygen is installed
if ! command -v doxygen &> /dev/null; then
    echo -e "${RED}Error: Doxygen is not installed.${NC}"
    echo -e "${YELLOW}Please install Doxygen to generate documentation:${NC}"
    echo "  - Linux: sudo apt-get install doxygen graphviz"
    echo "  - macOS: brew install doxygen graphviz"
    exit 1
fi

# Make sure build directory exists
BUILD_DIR="build"
if [ ! -d "$BUILD_DIR" ]; then
    echo -e "${YELLOW}Creating build directory...${NC}"
    mkdir -p "$BUILD_DIR"
fi

# Configure the project if it hasn't been configured yet
if [ ! -f "$BUILD_DIR/CMakeCache.txt" ]; then
    echo -e "${YELLOW}Configuring the project...${NC}"
    cd "$BUILD_DIR"
    cmake .. -DBUILD_DOCUMENTATION=ON
    cd ..
else
    # Make sure documentation is enabled
    grep -q "BUILD_DOCUMENTATION:BOOL=ON" "$BUILD_DIR/CMakeCache.txt" || {
        echo -e "${YELLOW}Enabling documentation build...${NC}"
        cd "$BUILD_DIR"
        cmake .. -DBUILD_DOCUMENTATION=ON
        cd ..
    }
fi

# Generate documentation
echo -e "${YELLOW}Generating documentation...${NC}"
cd "$BUILD_DIR"
cmake --build . --target docs

# Check if the documentation was generated successfully
if [ ! -d "docs/html" ]; then
    echo -e "${RED}Error: Documentation generation failed.${NC}"
    exit 1
fi

echo -e "${GREEN}Documentation generated successfully!${NC}"
echo -e "HTML documentation: ${BLUE}$PWD/docs/html/index.html${NC}"

# Generate certification documentation
echo -e "${YELLOW}Generating certification documentation...${NC}"
cmake --build . --target cert_docs

echo -e "${GREEN}Certification documentation generated successfully!${NC}"
echo -e "Certification documentation: ${BLUE}$PWD/docs/certification/index.html${NC}"

# Check if Python is installed for running the coverage analysis
if command -v python3 &> /dev/null; then
    echo -e "${YELLOW}Analyzing documentation coverage...${NC}"
    cd ..
    python3 tools/doxygen_coverage.py --xml-dir "$BUILD_DIR/docs/xml" --output "$BUILD_DIR/docs/doc_coverage_report.html"
    
    echo -e "${GREEN}Documentation coverage report generated!${NC}"
    echo -e "Coverage report: ${BLUE}$BUILD_DIR/docs/doc_coverage_report.html${NC}"
else
    echo -e "${YELLOW}Warning: Python 3 not found. Skipping documentation coverage analysis.${NC}"
fi

echo -e "${GREEN}Documentation generation complete!${NC}"
echo
echo -e "${BLUE}Documentation files:${NC}"
echo -e "  - HTML documentation: ${BLUE}$BUILD_DIR/docs/html/index.html${NC}"
echo -e "  - Certification documentation: ${BLUE}$BUILD_DIR/docs/certification/index.html${NC}"
echo -e "  - Coverage report: ${BLUE}$BUILD_DIR/docs/doc_coverage_report.html${NC}"

# Make the script executable
chmod +x "$SCRIPT_DIR/generate_docs.sh"