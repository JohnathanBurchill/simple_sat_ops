/*

    Simple Satellite Operations  unit_tests/cam_jpeg_selftest.c

    Coverage for utils/cam_jpeg.c -- decoding the JPEG a boom-camera file
    carries as hex "@IIIITTTThhh...\r\n" sentences (28 image bytes each).

    The oracle is a hand-built camera file with known, distinct byte patterns
    per sentence, so every placement, gap, dedup, and order case maps to an
    exact expected output byte -- a misplacement, an off-by-one in the 9-char
    header skip, or a swapped nibble lands on the wrong value and fails. The
    cases exercised, each of which has bitten a real decoder:

      - a clean sentence placed at index*28,
      - a sentence partly eaten by a '?' gap (keep the intact leading bytes),
      - the SAME sentence retransmitted complete (the partial copy is filled
        in, not clobbered; the per-sentence tally doesn't exceed the total),
      - a sentence that never arrived (stays at the fill byte),
      - a sentence that arrives AFTER the 0xFACE end-marker (out of order, and
        the sentinel must not stop the scan or be placed as image data).

    The standard JPEG header the decoder supplies when a picture's own is lost
    or damaged is checked against a real picture's header (the first 22
    sentences of the 2026-06-01 picture, below): restored byte for byte when
    sentences 0-20 are lost, a wrong byte corrected, never counted as received,
    and a header mostly unlike it left as it came. The same tables open the
    JPEGs the satellite makes on board, after an EXIF segment, and
    cam_jpeg_repair_onboard is checked on one built around that header: a
    whole one left alone, a wrong EXIF length and table bytes put right, a
    lost start found by the tables that arrived or by the EXIF length (with
    the bytes it settles: the markers and tables, not the EXIF body), and a
    file nothing like it left as it came.

    It also covers cam_jpeg_equalize_rgb8, the viewer's histogram
    equalization, against values worked by hand from the textbook mapping:
    the darkest-level offset, rounding, brightness-only shifting that keeps a
    pixel's colour, clamping at 255, and a picture of one brightness. And
    cam_jpeg_stretch_rgb8, colours stretched to full scale: each colour on
    its own range, rounding, a colour already at full range, and a colour
    holding one value. And cam_jpeg_luma_window, the autoscale range: which
    sorted places the percentiles land on, brightness as luma rather than a
    single channel, and the one-level-wide range of a flat picture.

    cam_jpeg_onboard_attitude is checked on the header of a real picture,
    2026-12-04 18:58:36: its angles and mode as printed there, and nothing
    from it once a byte is missing, once it no longer reads as JSON, once an
    angle is past half a turn, or once the file ends inside it.

    Exit status: 0 = all tests passed, non-zero = failure.

    Copyright (C) 2026  Johnathan K Burchill

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.
*/

#include "cam_jpeg.h"
#include "tap.h"

#include <stdint.h>
#include <string.h>
#include <stdlib.h>

#define DB CAM_JPEG_SENTENCE_DATA_BYTES   // 28

// The first 22 sentences of camera/2026-06-01_capture.img, the boom camera's
// first picture, as downloaded: the JPEG header fills sentences
// 0 to 20 and the first byte of sentence 21, where the image data begins. A
// different picture from the one cam_jpeg.c copied its standard header from,
// so the header tests below also check that the two pictures' headers agree.
static const char real_head[] =
    "START_CAM:\n"
    "@00000174FFD8FFDB0084000D09090B0A080D0B0A0B0E0E0D0F13201513121213\r\n"
    "@00010174271C1E17202E2931302E292D2C333A4A3E333646372C2D405741464C\r\n"
    "@000201744E525352323E5A615A50604A51524F010E0E0E131113261515264F35\r\n"
    "@000301742D354F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F\r\n"
    "@000401744F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4F4FFFC401A2\r\n"
    "@000501740000010501010101010100000000000000000102030405060708090A\r\n"
    "@000601740B100002010303020403050504040000017D01020300041105122131\r\n"
    "@00070174410613516107227114328191A1082342B1C11552D1F0243362728209\r\n"
    "@000801740A161718191A25262728292A3435363738393A434445464748494A53\r\n"
    "@000901745455565758595A636465666768696A737475767778797A8384858687\r\n"
    "@000A017488898A92939495969798999AA2A3A4A5A6A7A8A9AAB2B3B4B5B6B7B8\r\n"
    "@000B0174B9BAC2C3C4C5C6C7C8C9CAD2D3D4D5D6D7D8D9DAE1E2E3E4E5E6E7E8\r\n"
    "@000C0174E9EAF1F2F3F4F5F6F7F8F9FA01000301010101010101010100000000\r\n"
    "@000D017400000102030405060708090A0B110002010204040304070504040001\r\n"
    "@000E01740277000102031104052131061241510761711322328108144291A1B1\r\n"
    "@000F0174C109233352F0156272D10A162434E125F11718191A262728292A3536\r\n"
    "@001001743738393A434445464748494A535455565758595A636465666768696A\r\n"
    "@00110174737475767778797A82838485868788898A92939495969798999AA2A3\r\n"
    "@00120174A4A5A6A7A8A9AAB2B3B4B5B6B7B8B9BAC2C3C4C5C6C7C8C9CAD2D3D4\r\n"
    "@00130174D5D6D7D8D9DAE2E3E4E5E6E7E8E9EAF2F3F4F5F6F7F8F9FAFFC00011\r\n"
    "@001401740801E0028003012200021101031101FFDA000C03010002110311003F\r\n"
    "@0015017400E7DC5446A66435091CD7421094D634A4D464D520109A61A76690D3\r\n";
#define REAL_HEAD_HEADER_BYTES 589
#define REAL_SENTENCE_AT(k) (11 + 67 * (k))

// Append a sentence header "@IIIITTTT" then `nbytes` of value `val` as hex.
// If `gap` is non-zero, the hex stops short with a run of '?' (a lost tail)
// instead of "\r\n"; otherwise it closes with "\r\n".
static char *emit(char *w, int index, int total, uint8_t val, int nbytes, int gap)
{
    static const char H[] = "0123456789ABCDEF";
    w += sprintf(w, "@%04X%04X", index, total);
    for (int i = 0; i < nbytes; i++) { *w++ = H[val >> 4]; *w++ = H[val & 0xF]; }
    if (gap) { for (int i = 0; i < 6; i++) *w++ = '?'; }
    else     { *w++ = '\r'; *w++ = '\n'; }
    *w = '\0';
    return w;
}

int main(void)
{
    char buf[4096];
    char *w = buf;
    w += sprintf(w, "START_CAM:\n");
    w = emit(w, 0, 4, 0xA0, DB, 0);          // sentence 0: clean, full 28 bytes
    w = emit(w, 1, 4, 0xA1, 10, 1);          // sentence 1: partial -- only 10 bytes, then a gap
    w = emit(w, 1, 4, 0xB1, DB, 0);          // sentence 1 retransmit: complete (fills bytes 10..27)
    // sentence 2 never arrives -- represent the hole as a run of '?'
    for (int i = 0; i < 10; i++) *w++ = '?';
    w = emit(w, 0xFACE, 4, 0x00, DB, 0);     // end-marker sentence (no image data)
    w = emit(w, 3, 4, 0xA3, DB, 0);          // sentence 3: AFTER the sentinel (out of order)
    *w = '\0';
    long flen = (long) (w - buf);

    // --- is-camera-file detector -------------------------------------
    tap_ok(cam_jpeg_is_camera_file((const uint8_t *) buf, flen),
           "START_CAM file is recognised as a camera file");
    tap_ok(!cam_jpeg_is_camera_file((const uint8_t *) "GARBAGE___", 10),
           "non-START_CAM bytes are not a camera file");
    tap_ok(!cam_jpeg_is_camera_file((const uint8_t *) "START", 5),
           "too-short buffer is not a camera file");

    // --- decode ------------------------------------------------------
    cam_jpeg_stats_t st;
    long jlen = 0;
    uint8_t *img = cam_jpeg_decode((const uint8_t *) buf, flen, 0x00, &st, &jlen);
    tap_ok(img != NULL, "decode returns an image");
    if (img == NULL) { tap_diag("decode failed; cannot continue"); return tap_done(); }

    // Size comes from the declared total (TTTT=4), 28 bytes each.
    tap_okf(jlen == 4 * DB, "image length == total*28 == %d (got %ld)", 4 * DB, jlen);
    tap_okf(st.n_sentences == 4, "n_sentences == 4 (got %ld)", st.n_sentences);

    // Byte placement: each present sentence's block holds its own pattern, the
    // missing one holds the fill, and the retransmit completed sentence 1's tail.
    int s0 = 1, s1 = 1, s2 = 1, s3 = 1;
    for (int b = 0; b < DB; b++) {
        if (img[0 * DB + b] != 0xA0) s0 = 0;
        // sentence 1: first 10 bytes from the partial (0xA1), the rest from the
        // retransmit (0xB1) -- fill-if-absent must NOT overwrite the first 10.
        uint8_t want1 = (b < 10) ? 0xA1 : 0xB1;
        if (img[1 * DB + b] != want1) s1 = 0;
        if (img[2 * DB + b] != 0x00) s2 = 0;   // never arrived -> fill
        if (img[3 * DB + b] != 0xA3) s3 = 0;
    }
    tap_ok(s0, "sentence 0 placed at offset 0");
    tap_ok(s1, "sentence 1: partial 10 bytes kept, tail completed by retransmit");
    tap_ok(s2, "sentence 2 (lost) left at the 0x00 fill");
    tap_ok(s3, "sentence 3 placed despite arriving after the end-marker");

    // Stats: 3 of 4 sentences present, exactly one of them partial; recovered
    // byte count = 28+28+0+28; the sentinel was seen but never placed.
    tap_okf(st.sentences_present == 3, "sentences_present == 3 (got %ld)", st.sentences_present);
    tap_okf(st.partial_sentences == 0,
            "partial_sentences == 0 after retransmit completes it (got %ld)", st.partial_sentences);
    tap_okf(st.recovered_bytes == 3 * DB,
            "recovered_bytes == %d (got %ld)", 3 * DB, st.recovered_bytes);
    tap_ok(st.saw_end_sentinel, "0xFACE end-marker sentence was seen");
    free(img);

    // --- a still-partial sentence is reported as partial -------------
    // Same file minus the retransmit: sentence 1 stays 10/28 -> one partial.
    {
        char b2[4096]; char *p = b2;
        p += sprintf(p, "START_CAM:\n");
        p = emit(p, 0, 4, 0xA0, DB, 0);
        p = emit(p, 1, 4, 0xA1, 10, 1);        // partial, never completed
        p = emit(p, 3, 4, 0xA3, DB, 0);
        *p = '\0';
        cam_jpeg_stats_t s2st; long l2 = 0;
        uint8_t *i2 = cam_jpeg_decode((const uint8_t *) b2, (long)(p - b2), 0x00, &s2st, &l2);
        tap_ok(i2 != NULL, "second file decodes");
        tap_okf(s2st.sentences_present == 3 && s2st.partial_sentences == 1,
                "uncompleted 10/28 sentence counts as 1 partial of 3 present "
                "(got %ld present, %ld partial)", s2st.sentences_present, s2st.partial_sentences);
        tap_okf(s2st.recovered_bytes == 2 * DB + 10,
                "recovered_bytes == %d (got %ld)", 2 * DB + 10, s2st.recovered_bytes);
        free(i2);
    }

    // --- fill byte is honoured ---------------------------------------
    {
        uint8_t *iff = cam_jpeg_decode((const uint8_t *) buf, flen, 0xFF, NULL, NULL);
        tap_ok(iff != NULL && iff[2 * DB] == 0xFF,
               "lost sentence honours a non-zero fill (0xFF)");
        free(iff);
    }

    // --- empty / non-camera input doesn't crash or fabricate ---------
    tap_ok(cam_jpeg_decode((const uint8_t *) "", 0, 0, NULL, NULL) == NULL,
           "empty input returns NULL");
    tap_ok(cam_jpeg_decode((const uint8_t *) "no sentences here", 17, 0, NULL, NULL) == NULL,
           "input with no '@' sentences returns NULL");

    // --- the standard header ------------------------------------------
    // The reference is the 2026-06-01 picture's own header, decoded from the
    // sentences it arrived in. It must open with the JPEG start-of-image
    // marker and carry the start-of-scan marker at byte 575, or the fixture
    // is not the header it claims to be.
    {
        long rlen = (long) strlen(real_head);
        cam_jpeg_stats_t rst;
        long rjlen = 0;
        uint8_t *ref = cam_jpeg_decode((const uint8_t *) real_head, rlen, 0x00, &rst, &rjlen);
        tap_ok(ref != NULL && rjlen > REAL_HEAD_HEADER_BYTES
               && ref[0] == 0xFF && ref[1] == 0xD8 && ref[575] == 0xFF && ref[576] == 0xDA,
               "real header decodes: start-of-image at 0, start-of-scan at 575");
        tap_okf(rst.header_supplied == 0,
                "a header that arrived whole is left alone (supplied %ld)", rst.header_supplied);

        char f[sizeof real_head];

        // Sentences 0 to 20 lost: the header comes back byte for byte, and
        // the counts still say only sentence 21 arrived.
        memcpy(f, real_head, sizeof real_head);
        memset(f + REAL_SENTENCE_AT(0), '?', (size_t) (REAL_SENTENCE_AT(21) - REAL_SENTENCE_AT(0)));
        cam_jpeg_stats_t st1;
        long l1 = 0;
        uint8_t *o1 = cam_jpeg_decode((const uint8_t *) f, rlen, 0x00, &st1, &l1);
        tap_ok(o1 != NULL && ref != NULL && memcmp(o1, ref, REAL_HEAD_HEADER_BYTES) == 0,
               "header lost with sentences 0-20 is restored byte for byte");
        tap_okf(st1.header_supplied == REAL_HEAD_HEADER_BYTES - 1,
                "588 header bytes supplied, byte 588 arrived in sentence 21 (got %ld)",
                st1.header_supplied);
        tap_okf(st1.recovered_bytes == DB && st1.sentences_present == 1,
                "supplied bytes are not counted as received (got %ld bytes, %ld sentences)",
                st1.recovered_bytes, st1.sentences_present);
        free(o1);

        // Only sentence 1 arrived, with one hex digit wrong, as a packet
        // that failed its checksum can leave it: the wrong byte is replaced
        // along with the missing ones.
        memcpy(f, real_head, sizeof real_head);
        memset(f + REAL_SENTENCE_AT(0), '?', (size_t) (REAL_SENTENCE_AT(1) - REAL_SENTENCE_AT(0)));
        memset(f + REAL_SENTENCE_AT(2), '?', (size_t) (REAL_SENTENCE_AT(21) - REAL_SENTENCE_AT(2)));
        char *digit = f + REAL_SENTENCE_AT(1) + 9;
        *digit = (*digit == '0') ? '1' : '0';
        cam_jpeg_stats_t st2;
        uint8_t *o2 = cam_jpeg_decode((const uint8_t *) f, rlen, 0x00, &st2, NULL);
        tap_ok(o2 != NULL && ref != NULL && memcmp(o2, ref, REAL_HEAD_HEADER_BYTES) == 0,
               "a damaged byte in a partial header is corrected too");
        tap_okf(st2.header_supplied == 561,
                "561 bytes supplied: 560 missing plus 1 wrong (got %ld)", st2.header_supplied);
        free(o2);

        // Sentences 0 to 9 all 0x11 and the rest intact: 280 of the 589
        // header bytes disagree, so this is not the standard header and it
        // must come through as it arrived.
        memcpy(f, real_head, sizeof real_head);
        for (int k = 0; k < 10; k++)
            memset(f + REAL_SENTENCE_AT(k) + 9, '1', 2 * DB);
        cam_jpeg_stats_t st3;
        uint8_t *o3 = cam_jpeg_decode((const uint8_t *) f, rlen, 0x00, &st3, NULL);
        int kept = o3 != NULL;
        for (int b = 0; kept && b < 10 * DB; b++) if (o3[b] != 0x11) kept = 0;
        tap_okf(kept && st3.header_supplied == 0,
                "a header mostly unlike the standard one is not replaced (supplied %ld)",
                st3.header_supplied);
        free(o3);
        free(ref);
    }

    // --- the header of a JPEG made on board ---------------------------------
    // From 2026-11-17 the satellite also writes each picture as a JPEG file:
    // start of image, an EXIF segment, then the standard header's tables
    // without their start-of-image marker. The fixture is built that way
    // around the 2026-06-01 picture's own header, decoded from real_head: a
    // 405-byte EXIF body of varied values, so the EXIF length field reads 407
    // and the tables start at byte 411, followed by the 27 image bytes
    // real_head carries. A table restored one byte off, or an EXIF length
    // that does not lead to the tables, fails the byte-for-byte comparisons.
    {
        enum { EXIF_BODY = 405, T = 6 + EXIF_BODY, NTAB = REAL_HEAD_HEADER_BYTES - 2 };
        long rjlen = 0;
        uint8_t *ref = cam_jpeg_decode((const uint8_t *) real_head, (long) strlen(real_head),
                                       0x00, NULL, &rjlen);
        long after = 22 * DB - 2;               // tables and image bytes after SOI
        long olen = T + after;
        uint8_t *orig = (uint8_t *) malloc((size_t) olen);
        uint8_t *jpg = (uint8_t *) malloc((size_t) olen);
        uint8_t *present = (uint8_t *) malloc((size_t) olen);
        uint8_t *settled = (uint8_t *) malloc((size_t) olen);
        int built = ref != NULL && rjlen >= 22 * DB && orig && jpg && present && settled;
        tap_ok(built, "on-board fixture built from the real header");
        if (built) {
            const uint8_t lead[6] = { 0xFF, 0xD8, 0xFF, 0xE1, 0x01, 0x97 };   // 407
            memcpy(orig, lead, sizeof lead);
            for (int b = 0; b < EXIF_BODY; b++) orig[6 + b] = (uint8_t) (0x20 + b % 90);
            memcpy(orig + T, ref + 2, (size_t) after);

            // Everything arrived: nothing to do.
            memcpy(jpg, orig, (size_t) olen);
            memset(present, 1, (size_t) olen);
            long n0 = cam_jpeg_repair_onboard(jpg, olen, present, NULL);
            tap_okf(n0 == 0 && memcmp(jpg, orig, (size_t) olen) == 0,
                    "a whole on-board header is left alone (changed %ld)", n0);

            // Damaged copies won the vote over the EXIF length (now 0x0123)
            // and five table bytes: all seven put right, nothing else touched.
            memcpy(jpg, orig, (size_t) olen);
            jpg[4] = 0x01; jpg[5] = 0x23;
            for (int k = 0; k < 5; k++) jpg[T + 40 + 97 * k] ^= 0x5A;
            long n1 = cam_jpeg_repair_onboard(jpg, olen, present, NULL);
            tap_okf(n1 == 6 && memcmp(jpg, orig, (size_t) olen) == 0,
                    "a wrong EXIF length and five wrong table bytes are put right "
                    "(changed %ld; the length's high byte was right)", n1);

            // The first 711 bytes never arrived (held at 0): the tables are
            // found from the 287 of theirs that did, and the start-of-image
            // marker, EXIF marker and length go back in front of them. The
            // EXIF body has no standard to come from and stays missing, and
            // the bytes the header settles are the six in front and the
            // tables, not one more or less: a damaged EXIF body still needs
            // a clean copy of its own.
            memcpy(jpg, orig, (size_t) olen);
            memset(jpg, 0, T + 300);
            memset(present, 0, T + 300);
            memset(settled, 0, (size_t) olen);
            long n2 = cam_jpeg_repair_onboard(jpg, olen, present, settled);
            int body_left = 1;
            for (int b = 6; b < T; b++) if (jpg[b] != 0) body_left = 0;
            int settled_right = 1;
            for (long b = 0; b < olen; b++)
                if (settled[b] != (b < 6 || (b >= T && b < T + NTAB))) settled_right = 0;
            tap_okf(n2 == 6 + 300 && memcmp(jpg, orig, 6) == 0
                    && memcmp(jpg + T, orig + T, (size_t) after) == 0 && body_left,
                    "lost header found by the tables that arrived (changed %ld)", n2);
            tap_ok(settled_right, "the bytes the header settles are its markers and tables");

            // None of the tables arrived, so nothing places them by content,
            // but the EXIF length did: it says where they go.
            memcpy(jpg, orig, (size_t) olen);
            memset(present, 1, (size_t) olen);
            memset(jpg + T - 10, 0, NTAB + 10);
            memset(present + T - 10, 0, NTAB + 10);
            long n3 = cam_jpeg_repair_onboard(jpg, olen, present, NULL);
            tap_okf(n3 == NTAB && memcmp(jpg + T, orig + T, (size_t) after) == 0,
                    "tables placed by the EXIF length when too few arrived (changed %ld)", n3);

            // A file whose bytes are nothing like the tables anywhere is not
            // an on-board JPEG to repair, and comes through as it arrived,
            // with nothing in it settled.
            memset(jpg, 0x11, (size_t) olen);
            memset(present, 1, (size_t) olen);
            memset(settled, 0, (size_t) olen);
            long n4 = cam_jpeg_repair_onboard(jpg, olen, present, settled);
            int same = 1;
            for (long b = 0; b < olen; b++) if (jpg[b] != 0x11 || settled[b]) same = 0;
            tap_okf(n4 == 0 && same, "bytes unlike the tables are left alone (changed %ld)", n4);
        }
        free(orig); free(jpg); free(present); free(settled); free(ref);
    }

    // --- the attitude in an on-board JPEG's header ----------------------
    // The EXIF text of fs_boomcam_20261204_185836.jpg, as `strings` prints
    // it, between bytes like those either side of it in the file.
    {
        static const char real[] =
            "{\"blob\":\"camera_capture_v2\",\"lighting\":\"n\",\"epoch_ms\":1796410716428,"
            "\"sync_src\":\"G\",\"sec_since_sync\":727,\"adcs\":{\"ok\":true,\"ctrl_mode\":7,"
            "\"est_mode\":6,\"rpy_deg\":[-0.28,-4.48,0.09],\"target\":{\"lon_deg\":80.559998,"
            "\"lat_deg\":72.889999,\"alt_m\":90458.0}}}";
        enum { LEAD = 48, NTEXT = sizeof real - 1, NFILE = LEAD + NTEXT + 40 };
        uint8_t jpg[NFILE], present[NFILE];
        int mode;
        double a[3];
#define FRESH() do { \
            memset(jpg, 0xFF, sizeof jpg); memset(present, 1, sizeof present); \
            memcpy(jpg + LEAD, real, NTEXT); \
            mode = -7; a[0] = a[1] = a[2] = 999.0; } while (0)
#define UNTOUCHED() (mode == -7 && a[0] == 999.0 && a[1] == 999.0 && a[2] == 999.0)
#define AT(s) (jpg + LEAD + (strstr(real, s) - real))

        FRESH();
        int got = cam_jpeg_onboard_attitude(jpg, NFILE, present, &mode, a);
        tap_okf(got == 1 && mode == 6 && a[0] == -0.28 && a[1] == -4.48 && a[2] == 0.09,
                "a real picture's header gives mode 6, roll -0.28, pitch -4.48, yaw 0.09 "
                "(got %d: %d, %g %g %g)", got, mode, a[0], a[1], a[2]);

        // One byte that never arrived, well away from the angles: the packet
        // it was in may have been put together from guesses.
        FRESH();
        present[LEAD + 12] = 0;
        got = cam_jpeg_onboard_attitude(jpg, NFILE, present, &mode, a);
        tap_ok(got == 0 && UNTOUCHED(), "a header with a byte missing gives nothing");

        // The angles still parse, but a quote elsewhere has turned into a #.
        FRESH();
        *AT("\"sync_src\"") = '#';
        got = cam_jpeg_onboard_attitude(jpg, NFILE, present, &mode, a);
        tap_ok(got == 0 && UNTOUCHED(), "a header that is not JSON gives nothing");

        // -4.48 to -4.4x: a number that stops short.
        FRESH();
        *AT("8,0.09") = 'x';
        got = cam_jpeg_onboard_attitude(jpg, NFILE, present, &mode, a);
        tap_ok(got == 0 && UNTOUCHED(), "a damaged angle gives nothing");

        // Damage that still reads as a number, but as no attitude there is.
        FRESH();
        memcpy(AT("-4.48"), "448.0", 5);
        got = cam_jpeg_onboard_attitude(jpg, NFILE, present, &mode, a);
        tap_ok(got == 0 && UNTOUCHED(), "a pitch of 448 degrees gives nothing");

        // Cut off one byte before the closing brace: what is past `len` is
        // the rest of a good header and must not be read.
        FRESH();
        got = cam_jpeg_onboard_attitude(jpg, LEAD + NTEXT - 1, present, &mode, a);
        tap_ok(got == 0 && UNTOUCHED(), "a file that ends inside the header gives nothing");

        // An ADCS that gave no angles leaves none to find.
        static const char none[] = "{\"blob\":\"camera_capture_v2\",\"adcs\":{\"ok\":false}}";
        FRESH();
        memset(jpg, 0xFF, sizeof jpg);
        memcpy(jpg + LEAD, none, sizeof none - 1);
        got = cam_jpeg_onboard_attitude(jpg, NFILE, present, &mode, a);
        tap_ok(got == 0 && UNTOUCHED(), "a header without angles gives nothing");
#undef FRESH
#undef UNTOUCHED
#undef AT
    }

    // --- histogram equalization ---------------------------------------
    // Expected values are worked by hand from the textbook mapping,
    // round(255 (cdf(v) - cdf_min) / (npix - cdf_min)), with BT.601 luma.

    // Grey levels 10, 10, 20, 30: cdf 2, 3, 4 and cdf_min 2, so they go to
    // 0, 0, 128 (127.5 rounded up) and 255. Two pixels share the darkest
    // level, which catches a cdf_min taken as 1.
    {
        uint8_t g[] = { 10, 10, 10,  10, 10, 10,  20, 20, 20,  30, 30, 30 };
        const uint8_t want[] = { 0, 0, 0,  0, 0, 0,  128, 128, 128,  255, 255, 255 };
        cam_jpeg_equalize_rgb8(g, 4);
        tap_ok(memcmp(g, want, sizeof want) == 0,
               "grey 10,10,20,30 equalize to 0,0,128,255");
    }

    // A coloured pixel moves by its brightness and keeps its colour.
    // (60,20,10) has luma (77*60 + 150*20 + 29*10 + 128) >> 8 = 31; with grey
    // 10 below it and grey 240 above, the levels go to 0, 128 and 255, so all
    // three channels rise by 97. Equalizing each channel on its own would
    // put red at 128, and an equal-weight brightness (30) would move them 98.
    {
        uint8_t px[] = { 10, 10, 10,  60, 20, 10,  240, 240, 240 };
        const uint8_t want[] = { 0, 0, 0,  157, 117, 107,  255, 255, 255 };
        cam_jpeg_equalize_rgb8(px, 3);
        tap_okf(memcmp(px, want, sizeof want) == 0,
                "(60,20,10) between grey 10 and 240 becomes (157,117,107) (got %d,%d,%d)",
                px[3], px[4], px[5]);
    }

    // A channel pushed past 255 stops there rather than wrapping. (250,200,200)
    // has luma 215 and is the brightest level, so it goes to 255 and every
    // channel rises by 40: red would be 290, which wraps to 34 in 8 bits.
    {
        uint8_t px[] = { 0, 0, 0,  250, 200, 200 };
        const uint8_t want[] = { 0, 0, 0,  255, 240, 240 };
        cam_jpeg_equalize_rgb8(px, 2);
        tap_okf(memcmp(px, want, sizeof want) == 0,
                "(250,200,200) beside black becomes (255,240,240) (got %d,%d,%d)",
                px[3], px[4], px[5]);
    }

    // One brightness throughout has nothing to spread (npix - cdf_min is 0)
    // and comes back untouched.
    {
        uint8_t px[] = { 90, 40, 30,  90, 40, 30,  90, 40, 30 };
        const uint8_t want[] = { 90, 40, 30,  90, 40, 30,  90, 40, 30 };
        cam_jpeg_equalize_rgb8(px, 3);
        tap_ok(memcmp(px, want, sizeof want) == 0,
               "a picture of one brightness is left as it is");
    }

    // --- colours stretched to full scale --------------------------------
    // Expected values are round(255 (v - lo) / (hi - lo)) per colour.

    // Each colour on its own range: red 50..150 and green 10..30 put their
    // middle values at 127.5, rounded up to 128; blue 200..210 has nothing
    // in the middle. One range shared by the three (10..210) would put the
    // first pixel's red at 51, not 0.
    {
        uint8_t px[] = { 50, 10, 200,  100, 20, 200,  150, 30, 210 };
        const uint8_t want[] = { 0, 0, 0,  128, 128, 0,  255, 255, 255 };
        cam_jpeg_stretch_rgb8(px, 3);
        tap_okf(memcmp(px, want, sizeof want) == 0,
                "colours stretched separately (got %d,%d,%d / %d,%d,%d / %d,%d,%d)",
                px[0], px[1], px[2], px[3], px[4], px[5], px[6], px[7], px[8]);
    }

    // A colour already spanning 0..255 comes back unchanged, and a colour
    // holding one value (green 90, blue 7) has no range to stretch and is
    // left as it is.
    {
        uint8_t px[] = { 0, 90, 7,  77, 90, 7,  255, 90, 7 };
        const uint8_t want[] = { 0, 90, 7,  77, 90, 7,  255, 90, 7 };
        cam_jpeg_stretch_rgb8(px, 3);
        tap_okf(memcmp(px, want, sizeof want) == 0,
                "full-range red and one-valued green, blue unchanged (got %d,%d,%d)",
                px[3], px[4], px[5]);
    }

    // --- the autoscale brightness range ---------------------------------
    // The 1st and 99th percentiles of BT.601 luma: the values at places
    // (n - 1) / 100 and (n - 1) * 99 / 100 of the sorted brightnesses.

    // 201 grey pixels, one at each level 0..200, sort to their own levels,
    // so places 2 and 198 are levels 2 and 198. The darkest and brightest
    // (0 and 200) would be the plain extremes; 1 and 197 are what counting
    // "at or past the place" instead of "past it" gives.
    {
        uint8_t px[201 * 3];
        for (int k = 0; k < 201; k++) px[3 * k] = px[3 * k + 1] = px[3 * k + 2] = (uint8_t) k;
        int lo = -1, hi = -1;
        cam_jpeg_luma_window(px, 201, &lo, &hi);
        tap_okf(lo == 2 && hi == 198, "grey 0..200 autoscale over 2..198 (got %d..%d)", lo, hi);
    }

    // Pure red has luma (77 * 255 + 128) >> 8 = 77, not its brightest
    // channel (255) or the mean of its three (85). A picture of one
    // brightness gets a range one level wide above it.
    {
        uint8_t px[] = { 255, 0, 0,  255, 0, 0,  255, 0, 0 };
        int lo = -1, hi = -1;
        cam_jpeg_luma_window(px, 3, &lo, &hi);
        tap_okf(lo == 77 && hi == 78, "pure red autoscales over 77..78 (got %d..%d)", lo, hi);
    }

    // All white has no level above it, so the range sits just below.
    {
        uint8_t px[] = { 255, 255, 255,  255, 255, 255 };
        int lo = -1, hi = -1;
        cam_jpeg_luma_window(px, 2, &lo, &hi);
        tap_okf(lo == 254 && hi == 255, "all white autoscales over 254..255 (got %d..%d)", lo, hi);
    }

    return tap_done();
}
