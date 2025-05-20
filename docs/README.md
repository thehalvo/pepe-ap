# Autopilot System Documentation

This directory contains the Doxygen-generated documentation for the Autopilot System project.

## Generating Documentation

To generate the documentation, use the following commands:

```bash
# Create build directory if not existing
mkdir -p build && cd build

# Configure with documentation enabled
cmake .. -DBUILD_DOCUMENTATION=ON

# Generate the documentation
cmake --build . --target docs
```

After running these commands, the HTML documentation will be available in the `docs/html` directory. Open `docs/html/index.html` in your browser to view it.

## Documentation Structure

The documentation includes:

- Class and namespace hierarchies
- Function documentation with parameters and return values
- Module organization
- Compliance with DO-178C requirements
- Development Assurance Level (DAL) classifications

## Commenting Standards

When contributing to this project, please follow these documentation standards:

1. **File Headers**: Every file should have a header with a brief description, copyright, and license information.

2. **Class/Struct Documentation**:
   - Brief description
   - Detailed description (if needed)
   - DAL classification
   - Related requirements

3. **Function Documentation**:
   - Brief description
   - Parameter descriptions
   - Return value description
   - Error conditions
   - Threading considerations (if applicable)

4. **Example Format**:
```cpp
/**
 * @brief Brief description of the function
 * 
 * Detailed description if needed, explaining purpose, 
 * algorithm, or special considerations.
 * 
 * DAL: A (if applicable)
 *
 * @param param1 Description of first parameter
 * @param param2 Description of second parameter
 * @return Description of return value
 * @throws Description of exceptions that might be thrown
 * 
 * @note Any additional notes about usage
 * @warning Important warnings about usage
 */
```