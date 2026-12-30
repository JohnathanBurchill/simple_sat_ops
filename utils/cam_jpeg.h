/*

    Simple Satellite Operations  utils/cam_jpeg.h

    Decode the JPEG carried by a boom-camera file, the two display filters
    frontiersat_camera_viewer offers on a decoded picture -- histogram
    equalization (e) and stretching its colours to full scale (t) -- and the
    brightness range its autoscale (a) shows the picture over.

    The flight firmware (CTS-SAT-1, tag sat-1-rc3) writes a captured JPEG to a
    file that begins with the text header "START_CAM:\n" and then a run of fixed
    67-byte "sentences" the camera streams over its serial port:

        @IIIITTTThhhh...hh\r\n

    where IIII is the sentence's hex index, TTTT the total data-sentence count,
    and hhhh...hh is 56 hex digits = 28 bytes of JPEG data. Sentence N carries
    image bytes [N*28, N*28+28). Index 0xFACE marks the end and carries no data.

    Shared by utils/cam_reconstruct.c (the standalone tool) and
    utils/packet_browser.c (the "save camera JPEG" option in the bulk-file
    reconstruction view).

    Copyright (C) 2026  Johnathan K Burchill

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.

*/

#ifndef CAM_JPEG_H
#define CAM_JPEG_H

#include <stdint.h>

// Image data carried per camera sentence (56 hex chars = 28 bytes).
#define CAM_JPEG_SENTENCE_DATA_BYTES   28

typedef struct {
    long n_sentences;        // data sentences the image spans (declared total)
    long sentences_present;  // sentences with at least one byte recovered
    long partial_sentences;  // present sentences still missing some bytes
    long image_bytes;        // n_sentences * 28 (size of the returned buffer)
    long recovered_bytes;    // image bytes actually filled from sentences
    int  saw_end_sentinel;   // the 0xFACE end-marker sentence was seen
    long header_supplied;    // header bytes taken from the standard header, 0 if
                             // the picture's own arrived whole and clean
} cam_jpeg_stats_t;

// True if `buf` looks like a boom-camera file (starts with "START_CAM:").
int cam_jpeg_is_camera_file(const uint8_t *buf, long len);

// Decode the JPEG carried by a START_CAM camera file. `file`/`len` is the raw
// downloaded file; bytes lost in downlink can appear as a gap char ('?') or any
// other non-hex byte, and are simply skipped (a sentence partly eaten by a gap
// still contributes its intact leading bytes). Still-missing image bytes are
// set to `fill` so the JPEG stays byte-aligned for a tolerant decoder.
//
// Every boom-camera picture opens with the same 589-byte JPEG header (tables,
// frame and scan headers). When a picture's own header is incomplete or
// damaged but what did arrive agrees with that standard header, the standard
// header replaces it, so a picture whose first sentences were lost still
// decodes; stats->header_supplied counts the bytes it put in. Those bytes are
// not counted in recovered_bytes or sentences_present.
//
// Returns a malloc'd buffer of the reconstructed image (caller frees), with its
// length in *out_len, and fills *stats when non-NULL. Returns NULL on error (no
// sentences found, or out of memory).
uint8_t *cam_jpeg_decode(const uint8_t *file, long len, uint8_t fill,
                         cam_jpeg_stats_t *stats, long *out_len);

// Repair the header of a JPEG the satellite made on board. From 2026-11-17
// the capture blob (camera_capture_v2) also writes each picture as an
// ordinary JPEG, camera/....jpg beside the .img: the start-of-image marker,
// an EXIF segment of varying length (the blob, the capture time, the
// attitude), and then exactly the standard header above without its own
// first two bytes -- every picture's tables, frame and scan headers. When
// what arrived of those tables agrees with them (the same tolerance as
// above), they go in whole, and so do the start-of-image and EXIF markers
// and the EXIF length that leads to them, so a picture whose header came
// down damaged or with holes still decodes. The tables are found where the
// bytes that arrived match them best, or, when too few of them arrived to
// tell, where the EXIF length says. `present` flags the bytes that arrived.
// When `settled` is not NULL, each byte the standard header decides -- the
// markers, the EXIF length and the tables -- is flagged in it, whether it
// arrived right or not; the rest of it is left as it was. Returns the number
// of bytes changed, 0 when the tables are not found.
long cam_jpeg_repair_onboard(uint8_t *jpg, long len, const uint8_t *present,
                             uint8_t *settled);

// The attitude the capture blob wrote into an on-board JPEG's EXIF segment:
// the ADCS's own estimate at the moment of capture, read by the satellite
// itself, as roll, pitch and yaw in degrees in rpy_deg[0..2], and the
// estimation mode it was made in. The segment holds one line of JSON,
//
//   {"blob":"camera_capture_v3",...,"adcs":{"ok":true,"ctrl_mode":7,
//    "est_mode":6,"rpy_deg":[-0.28,-4.48,0.09],...}}
//
// and it has no checksum of its own, so it is believed only when every byte of
// it arrived (`present`) and it still reads as JSON from end to end. Returns 1
// when it gives an attitude, else 0 with the outputs left alone. Whether the
// mode is one that computes the angles is the caller's to judge.
int cam_jpeg_onboard_attitude(const uint8_t *jpg, long len, const uint8_t *present,
                              int *est_mode, double rpy_deg[3]);

// Histogram-equalize a decoded picture's brightness in place, leaving its
// colours alone. `rgb` holds `npix` pixels of 8-bit red, green, blue.
// Brightness is the luma the JPEG itself codes (0.299 R + 0.587 G + 0.114 B,
// ITU-R BT.601). Each brightness level moves to its place in the cumulative
// histogram, so the darkest level present becomes 0, the brightest 255, and the
// levels between spread out by how many pixels hold them. A pixel's three
// channels all move by the same amount, which keeps its JPEG chroma (Cb, Cr)
// unchanged until a channel reaches 0 or 255. A picture of one brightness
// throughout is left as it is.
void cam_jpeg_equalize_rgb8(uint8_t *rgb, long npix);

// Stretch each colour of a decoded picture to full scale, in place: red,
// green and blue are each mapped linearly from their own darkest value to 0
// and their own brightest to 255. `rgb` holds `npix` pixels of 8-bit red,
// green, blue. Stretching the three separately also removes a colour cast,
// since every colour ends up spanning the same range. A colour holding one
// value throughout is left as it is.
void cam_jpeg_stretch_rgb8(uint8_t *rgb, long npix);

// The brightness range to autoscale a decoded picture over: in *lo the 1st
// percentile of its BT.601 luma and in *hi the 99th, as levels 0..255 -- the
// values at places (npix - 1) / 100 and (npix - 1) * 99 / 100 of the sorted
// brightnesses, the same rule mpi_viewer's autoscale uses. Ignoring the
// darkest and brightest hundredth keeps a few hot pixels or town lights from
// setting the range. The range is always at least one level wide: a picture
// of one brightness v gets v to v + 1 (254 to 255 for white).
void cam_jpeg_luma_window(const uint8_t *rgb, long npix, int *lo, int *hi);

#endif
