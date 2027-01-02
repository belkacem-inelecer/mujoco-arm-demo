# Browse the API with Doxygen

Install Doxygen on Ubuntu or WSL if needed. The configuration was tested with version 1.9.8.

```bash
sudo apt install doxygen
```

From the repository root, build the reference and serve it locally.

```bash
doxygen docs/Doxyfile
python3 -m http.server 8000 --bind 127.0.0.1 --directory doxygen-output/html
```

Open [the documentation](http://127.0.0.1:8000/) in your browser. Search for `find_marks`, `control` or `LiveFeeds`. Use **Files** to distinguish modules with the same name. Click a definition to see its source. Press Ctrl+C to stop the server.

Run Doxygen again after editing source files. Check the exit status before using the output. Warnings fail the build. Generated HTML stays out of Git. The generator reads source files without importing MuJoCo or starting the simulator.

## Document a function

Use a Python docstring immediately after the signature. Describe the inputs, units, return value and any side effects. For example, a function that classifies an inspection could use this form.

```python
def verdict(count):
    """Return a status string for the number of visible paint marks.

    Eight marks yield PASS. Any other count yields REVIEW.
    """
```

Use Doxygen comment blocks with `@brief`, `@param` and `@return` for C++.
The reference lists undocumented functions too. Add descriptions in the source so the next build picks them up. Edit the overview in [overview.dox](overview.dox).
