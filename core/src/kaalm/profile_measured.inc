// Measured by tests/kaalm/test_kaalm_widths.cpp (KAALM_WIDTHS=1): {id, base, full, fading}. One level, so base == full.
// N=1 and N=2 for every rate, 16 kbit/s also N=3 and N=4; other N take the single station row of the same rate and variant.
// Thresholds are the SNR the receiver reports (AWGN); fading is the extra dB moderate fading needs.
{16, 18, 18, 7},   // 72 kbit/s, strong signal, N=1
{17, 11, 11, 6},   // 72 kbit/s, weak signal, N=1
{18, 12, 12, 7},   // 32 kbit/s, strong signal, N=1
{19, 9, 9, 3},   // 32 kbit/s, weak signal, N=1
{20, 12, 12, 7},   // 16 kbit/s, strong signal, N=1
{21, 6, 6, 6},   // 16 kbit/s, weak signal, N=1
{22, 10, 10, 6},   // 8 kbit/s, strong signal, N=1
{23, 5, 5, 5},   // 8 kbit/s, weak signal, N=1
{24, 9, 9, 5},   // 4 kbit/s, strong signal, N=1
{25, 4, 4, 4},   // 4 kbit/s, weak signal, N=1
{26, 9, 9, 5},   // 2 kbit/s, strong signal, N=1
{27, 4, 4, 6},   // 2 kbit/s, weak signal, N=1
{28, 9, 9, 3},   // 1 kbit/s, strong signal, N=1
{29, 4, 4, 4},   // 1 kbit/s, weak signal, N=1
{32, 12, 12, 7},   // 2 x 32 kbit/s, strong signal, N=2
{33, 9, 9, 5},   // 2 x 32 kbit/s, weak signal, N=2
{34, 12, 12, 7},   // 2 x 16 kbit/s, strong signal, N=2
{35, 6, 6, 4},   // 2 x 16 kbit/s, weak signal, N=2
{36, 10, 10, 7},   // 2 x 8 kbit/s, strong signal, N=2
{37, 5, 5, 5},   // 2 x 8 kbit/s, weak signal, N=2
{38, 10, 10, 4},   // 2 x 4 kbit/s, strong signal, N=2
{39, 4, 4, 4},   // 2 x 4 kbit/s, weak signal, N=2
{40, 9, 9, 6},   // 2 x 2 kbit/s, strong signal, N=2
{41, 4, 4, 4},   // 2 x 2 kbit/s, weak signal, N=2
{42, 8, 8, 4},   // 2 x 1 kbit/s, strong signal, N=2
{43, 3, 3, 4},   // 2 x 1 kbit/s, weak signal, N=2
{48, 12, 12, 7},   // 3 x 16 kbit/s, strong signal, N=3
{49, 6, 6, 4},   // 3 x 16 kbit/s, weak signal, N=3
{62, 12, 12, 7},   // 4 x 16 kbit/s, strong signal, N=4
