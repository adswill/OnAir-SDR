// Measured by tests/kaalm/test_kaalm_widths.cpp (KAALM_WIDTHS=1): {id, base, full, fading}. One level, so base == full.
// Single station rows for every rate, N=2 for every rate, and the wide rows (total width over 54 kHz: 72 kbit/s weak, 32 kbit/s weak N=3..8, 32 kbit/s
// strong N=7..8, 24 kbit/s weak N=3..8, 16 kbit/s weak N=4..8); other N take the single station row of the same rate and variant.
// Thresholds are the SNR the receiver reports (AWGN); fading is the extra dB moderate fading needs. 1 kbit/s strong at its narrowest grid (0.45 kHz)
// shows no fading figure (no pass up to 44 dB).
{12, 18, 18, 7},   // 72 kbit/s, strong signal, N=1
{13, 6, 6, 6},   // 72 kbit/s, weak signal, N=1
{14, 17, 17, 7},   // 32 kbit/s, strong signal, N=1
{15, 10, 10, 5},   // 32 kbit/s, weak signal, N=1
{16, 18, 18, 7},   // 24 kbit/s, strong signal, N=1
{17, 10, 10, 5},   // 24 kbit/s, weak signal, N=1
{18, 18, 18, 7},   // 16 kbit/s, strong signal, N=1
{19, 9, 9, 4},   // 16 kbit/s, weak signal, N=1
{20, 18, 18, 7},   // 8 kbit/s, strong signal, N=1
{21, 10, 10, 4},   // 8 kbit/s, weak signal, N=1
{22, 18, 18, 7},   // 4 kbit/s, strong signal, N=1
{23, 10, 10, 4},   // 4 kbit/s, weak signal, N=1
{24, 18, 18, 7},   // 2 kbit/s, strong signal, N=1
{25, 10, 10, 4},   // 2 kbit/s, weak signal, N=1
{26, 16, 16, 0},   // 1 kbit/s, strong signal, N=1
{27, 10, 10, 4},   // 1 kbit/s, weak signal, N=1
{28, 17, 17, 7},   // 2 x 32 kbit/s, strong signal, N=2
{29, 10, 10, 5},   // 2 x 32 kbit/s, weak signal, N=2
{30, 18, 18, 7},   // 2 x 24 kbit/s, strong signal, N=2
{31, 10, 10, 5},   // 2 x 24 kbit/s, weak signal, N=2
{32, 18, 18, 7},   // 2 x 16 kbit/s, strong signal, N=2
{33, 9, 9, 5},   // 2 x 16 kbit/s, weak signal, N=2
{34, 18, 18, 7},   // 2 x 8 kbit/s, strong signal, N=2
{35, 10, 10, 5},   // 2 x 8 kbit/s, weak signal, N=2
{36, 18, 18, 7},   // 2 x 4 kbit/s, strong signal, N=2
{37, 10, 10, 4},   // 2 x 4 kbit/s, weak signal, N=2
{38, 18, 18, 10},   // 2 x 2 kbit/s, strong signal, N=2
{39, 10, 10, 7},   // 2 x 2 kbit/s, weak signal, N=2
{40, 17, 17, 5},   // 2 x 1 kbit/s, strong signal, N=2
{41, 10, 10, 4},   // 2 x 1 kbit/s, weak signal, N=2
{43, 10, 10, 6},   // 3 x 32 kbit/s, weak signal, N=3
{45, 10, 10, 5},   // 3 x 24 kbit/s, weak signal, N=3
{57, 10, 10, 5},   // 4 x 32 kbit/s, weak signal, N=4
{59, 10, 10, 5},   // 4 x 24 kbit/s, weak signal, N=4
{61, 9, 9, 5},   // 4 x 16 kbit/s, weak signal, N=4
{71, 10, 10, 5},   // 5 x 32 kbit/s, weak signal, N=5
{73, 10, 10, 5},   // 5 x 24 kbit/s, weak signal, N=5
{75, 9, 9, 5},   // 5 x 16 kbit/s, weak signal, N=5
{85, 10, 10, 5},   // 6 x 32 kbit/s, weak signal, N=6
{87, 10, 10, 5},   // 6 x 24 kbit/s, weak signal, N=6
{89, 9, 9, 4},   // 6 x 16 kbit/s, weak signal, N=6
{98, 18, 18, 7},   // 7 x 32 kbit/s, strong signal, N=7
{99, 10, 10, 5},   // 7 x 32 kbit/s, weak signal, N=7
{101, 10, 10, 5},   // 7 x 24 kbit/s, weak signal, N=7
{103, 9, 9, 5},   // 7 x 16 kbit/s, weak signal, N=7
{112, 18, 18, 7},   // 8 x 32 kbit/s, strong signal, N=8
{113, 10, 10, 6},   // 8 x 32 kbit/s, weak signal, N=8
{115, 10, 10, 5},   // 8 x 24 kbit/s, weak signal, N=8
{117, 9, 9, 5},   // 8 x 16 kbit/s, weak signal, N=8
