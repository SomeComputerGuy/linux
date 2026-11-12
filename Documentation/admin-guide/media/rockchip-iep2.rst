.. SPDX-License-Identifier: GPL-2.0

Rockchip IEP2 deinterlacer driver
=================================

The rockchip-iep2 driver supports the IEP2 deinterlacer of the Rockchip RK3568
and RK3588 SoCs as a V4L2 memory to memory device. It is a different block from
the IEP of older Rockchip SoCs. The OUTPUT queue takes frames with both fields
interleaved (``V4L2_FIELD_INTERLACED_TB``, ``V4L2_FIELD_INTERLACED_BT`` or
``V4L2_FIELD_INTERLACED``), the CAPTURE queue returns progressive frames in the
same pixel format. A mem2mem device has no video standard, so for
``V4L2_FIELD_INTERLACED`` the driver takes the field order from the height:
bottom field first below 576 lines (525-line video), top field first
otherwise. Userspace that knows the order should use
``V4L2_FIELD_INTERLACED_TB`` or ``V4L2_FIELD_INTERLACED_BT``.

OUTPUT buffers with ``V4L2_FIELD_NONE`` are copied through unchanged. At field
rate such a buffer still produces one CAPTURE buffer, but it is only processed
once two CAPTURE buffers are queued.

The driver implements the following control.

``V4L2_CID_DEINTERLACING_MODE (menu)``
    The video deinterlacing mode. It selects both the algorithm and the output
    rate. The rate cannot be changed while one of the queues is streaming
    (``EBUSY``); a change of algorithm at the same rate is accepted at any
    time.

.. flat-table::
    :header-rows:  0
    :stub-columns: 0
    :widths:       1 4

    * - ``"Bob, Frame Rate" (0)``
      - The missing lines are interpolated within one field. One CAPTURE
        buffer is produced per OUTPUT buffer. This is the default.
    * - ``"Bob, Field Rate" (1)``
      - As above for both fields: two CAPTURE buffers are produced per OUTPUT
        buffer, the temporally first field first (e.g. 50i to 50p).
    * - ``"Motion Adaptive, Frame Rate" (2)``
      - Motion-adaptive, motion-compensated interpolation that uses the
        previous OUTPUT buffer as reference. The first frame of a stream is
        processed with bob. One CAPTURE buffer is produced per OUTPUT buffer.
        The driver holds the previous OUTPUT buffer until the next one has
        been processed, so at least two OUTPUT buffers are needed.
    * - ``"Motion Adaptive, Field Rate" (3)``
      - As above for both fields: two CAPTURE buffers are produced per OUTPUT
        buffer.

Both queues use ``V4L2_BUF_FLAG_TIMESTAMP_COPY``. At field rate both CAPTURE
buffers of an OUTPUT buffer carry its timestamp; the second one shows the
field that is half a frame period later.

The hardware reads past the end of the source image, so the ``sizeimage`` of
the OUTPUT format is 4 KiB larger than the image. Buffers queued on the
OUTPUT queue, including imported DMABUFs, must have at least that size. The
payload (``bytesused``) of an OUTPUT buffer must cover at least the image,
i.e. ``sizeimage`` minus the 4 KiB; a smaller payload is refused with
``EINVAL`` when the buffer is queued.
