// Test-vector producer: drives QSSTV's DRM transmitter (GPL-2-or-later) and writes its audio.
#include "drmtransmitter.h"
#include "csoundout.h"
#include "reedsolomoncoder.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
QString rxDRMImagesPath;
bool stopDRM = false;
unsigned int txTransportID = 0;
int numTxFrames = 0;
drmTxParams drmParams;
QList<short unsigned int> fixBlockList;
static std::vector<short> g_audio;
static int g_frames = 0, g_want = 0;
CSoundOut::CSoundOut() {}
CSoundOut::~CSoundOut() {}
bool CSoundOut::Write(CVector<short> &d) {
  for (int i = 0; i + 1 < d.Size(); i += 2) g_audio.push_back(d[i]);
  if (++g_frames >= g_want) stopDRM = true;
  return true;
}
static void le(FILE *f, unsigned v, int n) { for (int i = 0; i < n; i++) fputc((v >> (8 * i)) & 255, f); }
// name mode(0 A,1 B,2 E) occ(0,1) qam(0,1,2) prot(0 high,1 normal) interleave(0 long,1 short) rs(0..4) bytes frames
int main(int argc, char **argv) {
  if (argc != 10) return 2;
  drmTxParams p;
  p.robMode = atoi(argv[2]); p.bandwith = atoi(argv[3]); p.qam = atoi(argv[4]); p.protection = atoi(argv[5]);
  p.interleaver = atoi(argv[6]); p.reedSolomon = atoi(argv[7]); p.callsign = "N0CALL";
  const int len = atoi(argv[8]);
  g_want = atoi(argv[9]);
  QByteArray file;
  unsigned x = 1;
  for (int i = 0; i < len; i++) { x = x * 1103515245u + 12345u; file.append(char((x >> 16) & 255)); }
  QByteArray ba = file;
  QString format = "bin";
  if (p.reedSolomon) { reedSolomonCoder rs; rs.encode(ba, format, (eRSType)p.reedSolomon); format = rsTypeStr[p.reedSolomon]; }
  drmTransmitter tx;
  tx.init(&ba, QString(argv[1]), format, p);
  tx.start(true);
  // the transmitter runs at 48 kHz: windowed-sinc low-pass at 3600 Hz, then every 6th sample (8 kHz, the decoder's audio rate)
  const int T = 481;
  std::vector<double> h(T);
  double sum = 0;
  for (int i = 0; i < T; i++) {
    const double t = i - T / 2, w = 0.42 - 0.5 * std::cos(2 * M_PI * i / (T - 1)) + 0.08 * std::cos(4 * M_PI * i / (T - 1));
    h[i] = w * (t == 0 ? 2 * 3600.0 / 48000 : std::sin(2 * M_PI * 3600.0 / 48000 * t) / (M_PI * t));
    sum += h[i];
  }
  std::vector<double> y;
  double peak = 1;
  for (size_t m = 0; m + T <= g_audio.size(); m += 6) {
    double v = 0;
    for (int i = 0; i < T; i++) v += h[i] * g_audio[m + i];
    y.push_back(v / sum);
    peak = std::fmax(peak, std::fabs(y.back()));
  }
  FILE *f = fopen((std::string(argv[1]) + ".wav").c_str(), "wb");
  const unsigned n = y.size();
  fputs("RIFF", f); le(f, 36 + n, 4); fputs("WAVEfmt ", f); le(f, 16, 4); le(f, 1, 2); le(f, 1, 2);
  le(f, 8000, 4); le(f, 8000, 4); le(f, 1, 2); le(f, 8, 2); fputs("data", f); le(f, n, 4);
  for (double v : y) fputc((int)std::lround(128 + 127 * v / peak), f);
  fclose(f);
  printf("%s frames=%d samples=%u peak=%.0f txframes=%d\n", argv[1], g_frames, n, peak, numTxFrames);
  return 0;
}
