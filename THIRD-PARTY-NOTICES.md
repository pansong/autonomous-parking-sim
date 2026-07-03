# Third-Party Notices

This project includes third-party software under the licenses reproduced below.
These notices apply in addition to the project's own `LICENSE`.

## Reeds-Shepp planner (ported source)

`src/planning/reeds_shepp.js` is a JavaScript port/derivation of
`reeds_shepp_path_planning.py` from AtsushiSakai/PythonRobotics
(<https://github.com/AtsushiSakai/PythonRobotics>), used under the MIT License:

```
The MIT License (MIT)

Copyright (c) 2016 - 2021 Atsushi Sakai and other contributors:
https://github.com/AtsushiSakai/PythonRobotics/contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## Runtime and build dependencies

Installed via npm (not vendored in this source tree); their licenses apply as
distributed. three.js is embedded in production builds under its own `@license`
banner (preserved by the bundler).

- three.js — MIT
- Vite, esbuild, Rollup, PostCSS, nanoid, @types/estree, fsevents — MIT
- picocolors — ISC
- source-map-js — BSD-3-Clause (Mozilla Foundation)
