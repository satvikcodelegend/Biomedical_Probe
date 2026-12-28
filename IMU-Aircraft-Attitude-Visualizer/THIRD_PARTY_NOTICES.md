# Third-party notices

This repository includes source files supplied in the user's working project for the Waveshare ESP32-S3-Touch-LCD-1.28 board, including display, board configuration, touch and QMI8658 driver code. The upstream project is:

- https://github.com/waveshareteam/ESP32-S3-Touch-LCD-1.28

The upstream Waveshare repository identifies its project license as Apache License 2.0. The included board-driver files were supplied as part of the user's working project and are attributed to Waveshare. Preserve upstream notices and include the Apache-2.0 terms when redistributing those files. The current upstream license and source should be checked at the link above before publication. This repository's root MIT license applies to original project application code and documentation only, not automatically to third-party files.

The font header includes an STMicroelectronics copyright and redistribution notice. Its notice is retained in `src/fonts/fonts.h`; preserve the notice when redistributing the font files and comply with its conditions.

No claim is made that the third-party files were authored by this project's maintainer.

The supplied working folder also contained `ImageData.cpp` / `ImageData.h`, a large example image payload that is not referenced by the current application sketch or included drivers. It was omitted from this project package to avoid shipping unused demo assets. Add it back only if a future feature uses it, preserving its upstream notice and license.
