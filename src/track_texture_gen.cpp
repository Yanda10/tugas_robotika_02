// track_texture_gen.cpp
// Membuat gambar tekstur lantai (PNG grayscale) dari track.txt.
// Tanpa library tambahan: PNG ditulis manual memakai blok deflate "stored".
// Pemakaian: track_texture_gen <track.txt> <keluaran.png>

#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "lf_sim/track_map.hpp"

namespace
{

uint32_t Crc32(const std::vector<uint8_t> & buf)
{
  static uint32_t table[256];
  static bool init = false;
  if (!init) {
    for (uint32_t n = 0; n < 256; ++n) {
      uint32_t c = n;
      for (int k = 0; k < 8; ++k) {c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;}
      table[n] = c;
    }
    init = true;
  }
  uint32_t c = 0xFFFFFFFFu;
  for (uint8_t b : buf) {c = table[(c ^ b) & 0xFF] ^ (c >> 8);}
  return c ^ 0xFFFFFFFFu;
}

void PutBE32(std::vector<uint8_t> & v, uint32_t x)
{
  v.push_back(static_cast<uint8_t>(x >> 24));
  v.push_back(static_cast<uint8_t>(x >> 16));
  v.push_back(static_cast<uint8_t>(x >> 8));
  v.push_back(static_cast<uint8_t>(x));
}

void WriteChunk(std::ofstream & f, const char * type, const std::vector<uint8_t> & data)
{
  std::vector<uint8_t> len;
  PutBE32(len, static_cast<uint32_t>(data.size()));
  f.write(reinterpret_cast<const char *>(len.data()), 4);
  std::vector<uint8_t> td(type, type + 4);
  td.insert(td.end(), data.begin(), data.end());
  f.write(reinterpret_cast<const char *>(td.data()), td.size());
  std::vector<uint8_t> crc;
  PutBE32(crc, Crc32(td));
  f.write(reinterpret_cast<const char *>(crc.data()), 4);
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "Pemakaian: track_texture_gen <track.txt> <keluaran.png>\n";
    return 1;
  }
  lf_sim::TrackMap map;
  std::string err;
  if (!map.Load(argv[1], err)) {
    std::cerr << "Gagal: " << err << "\n";
    return 1;
  }
  const int n = map.Size();
  const uint8_t kWhite = 245, kBlack = 20;

  // Data mentah: tiap baris diawali byte filter 0
  std::vector<uint8_t> raw;
  raw.reserve(static_cast<size_t>(n + 1) * n);
  for (int j = 0; j < n; ++j) {
    raw.push_back(0);
    for (int i = 0; i < n; ++i) {raw.push_back(map.CellIsLine(i, j) ? kBlack : kWhite);}
  }

  // Aliran zlib dengan blok "stored" (tanpa kompresi)
  std::vector<uint8_t> z = {0x78, 0x01};
  size_t pos = 0;
  while (pos < raw.size()) {
    const size_t len = std::min<size_t>(65535, raw.size() - pos);
    const bool last = (pos + len == raw.size());
    z.push_back(last ? 1 : 0);
    z.push_back(static_cast<uint8_t>(len & 0xFF));
    z.push_back(static_cast<uint8_t>(len >> 8));
    z.push_back(static_cast<uint8_t>(~len & 0xFF));
    z.push_back(static_cast<uint8_t>((~len >> 8) & 0xFF));
    z.insert(z.end(), raw.begin() + pos, raw.begin() + pos + len);
    pos += len;
  }
  uint32_t a = 1, b = 0;
  for (uint8_t d : raw) {a = (a + d) % 65521; b = (b + a) % 65521;}
  PutBE32(z, (b << 16) | a);

  std::vector<uint8_t> ihdr;
  PutBE32(ihdr, n);
  PutBE32(ihdr, n);
  ihdr.insert(ihdr.end(), {8, 0, 0, 0, 0});  // 8-bit, grayscale

  std::ofstream f(argv[2], std::ios::binary);
  if (!f) {
    std::cerr << "Gagal menulis " << argv[2] << "\n";
    return 1;
  }
  const uint8_t sig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
  f.write(reinterpret_cast<const char *>(sig), 8);
  WriteChunk(f, "IHDR", ihdr);
  WriteChunk(f, "IDAT", z);
  WriteChunk(f, "IEND", {});

  std::cout << "Tekstur " << n << "x" << n << " ditulis ke " << argv[2]
            << " | ujung lintasan: (" << map.EndX() << ", " << map.EndY() << ")\n";
  return 0;
}
