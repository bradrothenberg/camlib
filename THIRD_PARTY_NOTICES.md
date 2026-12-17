# Third-party notices

camlib is released under the MIT license ([LICENSE](LICENSE)). It includes the
material below from other projects, under their own licences.

## Perfect Mondrian partition (data)

- **Source:** <https://github.com/skyho0526/perfect-mondrian-partition>,
  file `PerfectMondrian/Final.lean`, definition `exampleRects`, at commit
  `17e4caa35884f07043b6e4f767c47334f754e091`.
- **Licence:** Apache License, Version 2.0. A copy is in
  [licenses/Apache-2.0.txt](licenses/Apache-2.0.txt).
- **What is included:** the table of 42 rectangles (four whole numbers each),
  the side of the square and the common area, in
  `python/camlib/mondrian.py` (`RECTANGLES`, `SIDE`, `AREA`).
- **Changes:** the numbers are unchanged. They were rewritten from the source's
  syntax as Python tuples. No other part of the source (its proofs, text or
  build files) is included. Everything else in `python/camlib/mondrian.py`
  and its tests is camlib's own work under the MIT license.
- The source carries no `NOTICE` file and no copyright notice in the copied
  file.
