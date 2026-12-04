// track_map.hpp
// Peta lintasan untuk sensor IR. Dua sumber:
//   1. track.txt (segmen lurus/busur/pelat/celah) dirasterisasi menjadi grid
//   2. gambar PGM grayscale (lintasan buatan orang lain berbasis gambar)
// Nilai tiap sel = tingkat keabuan 0 (hitam) .. 255 (putih).
// Dipakai bersama oleh plugin sensor IR dan generator tekstur lantai, sehingga
// garis yang "dilihat" sensor dijamin sama persis dengan garis yang tampil di Gazebo.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace lf_sim
{

class TrackMap
{
public:
  // Format track.txt (satu perintah per baris, '#' = komentar):
  //   floor <ukuran_m> <jumlah_piksel>   lantai persegi, berpusat di (0,0)
  //   width <lebar_garis_m>
  //   start <x> <y> <yaw_derajat>
  //   S <panjang_m>                      segmen lurus
  //   L <jari_jari_m> <sudut_derajat>    belok kiri (busur)
  //   R <jari_jari_m> <sudut_derajat>    belok kanan (busur)
  //   P <panjang_m>                      pelat: garis tegak lurus arah jalan (tidak maju)
  //   G <panjang_m>                      celah: maju tanpa menggambar garis
  // (fungsi Load ada di bawah LoadPgm)
  //
  // Gambar PGM biner (P5, 8-bit). Baris pertama gambar = sisi +y lantai.
  bool LoadPgm(const std::string & path, double floor_size, std::string & err)
  {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
      err = "tidak bisa membuka " + path;
      return false;
    }
    std::string magic;
    int w = 0, h = 0, maxv = 0;
    f >> magic;
    auto skip_comments = [&f]() {
        f >> std::ws;
        while (f.peek() == '#') {std::string dummy; std::getline(f, dummy); f >> std::ws;}
      };
    skip_comments(); f >> w;
    skip_comments(); f >> h;
    skip_comments(); f >> maxv;
    f.get();  // satu spasi setelah header
    if (magic != "P5" || w <= 0 || w != h || maxv != 255) {
      err = "PGM harus P5, persegi, 8-bit: " + path;
      return false;
    }
    floor_size_ = floor_size;
    n_ = w;
    res_ = floor_size_ / n_;
    grid_.resize(static_cast<size_t>(n_) * n_);
    f.read(reinterpret_cast<char *>(grid_.data()), static_cast<std::streamsize>(grid_.size()));
    if (!f) {
      err = "data PGM terpotong: " + path;
      return false;
    }
    return true;
  }

  bool Load(const std::string & path, std::string & err)
  {
    std::ifstream f(path);
    if (!f) {
      err = "tidak bisa membuka " + path;
      return false;
    }

    std::vector<std::vector<std::string>> cmds;
    std::string line;
    while (std::getline(f, line)) {
      const auto hash = line.find('#');
      if (hash != std::string::npos) {line = line.substr(0, hash);}
      std::istringstream iss(line);
      std::vector<std::string> tok;
      std::string t;
      while (iss >> t) {tok.push_back(t);}
      if (!tok.empty()) {cmds.push_back(tok);}
    }

    double x = 0.0, y = 0.0, yaw = 0.0;
    try {
      // Lintasan pertama: pengaturan
      for (const auto & c : cmds) {
        if (c[0] == "floor" && c.size() >= 3) {
          floor_size_ = std::stod(c[1]);
          n_ = std::stoi(c[2]);
        } else if (c[0] == "width" && c.size() >= 2) {
          half_width_ = std::stod(c[1]) / 2.0;
        } else if (c[0] == "start" && c.size() >= 4) {
          x = std::stod(c[1]);
          y = std::stod(c[2]);
          yaw = std::stod(c[3]) * M_PI / 180.0;
        }
      }
      res_ = floor_size_ / n_;
      grid_.assign(static_cast<size_t>(n_) * n_, 255);
      const double step = res_ / 2.0;

      // Lintasan kedua: segmen garis
      Mark(x, y);
      for (const auto & c : cmds) {
        if (c[0] == "S" && c.size() >= 2) {
          const double len = std::stod(c[1]);
          const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
          for (int k = 1; k <= n; ++k) {
            Mark(x + std::cos(yaw) * len * k / n, y + std::sin(yaw) * len * k / n);
          }
          x += std::cos(yaw) * len;
          y += std::sin(yaw) * len;
        } else if (c[0] == "P" && c.size() >= 2) {
          // Garis melintang sepanjang len, berpusat di posisi sekarang
          const double len = std::stod(c[1]);
          const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
          for (int k = 0; k <= n; ++k) {
            const double u = -len / 2.0 + len * k / n;
            Mark(x - std::sin(yaw) * u, y + std::cos(yaw) * u);
          }
        } else if (c[0] == "G" && c.size() >= 2) {
          const double len = std::stod(c[1]);
          x += std::cos(yaw) * len;
          y += std::sin(yaw) * len;
        } else if ((c[0] == "L" || c[0] == "R") && c.size() >= 3) {
          const double r = std::stod(c[1]);
          const double ang = std::stod(c[2]) * M_PI / 180.0;
          const double dir = (c[0] == "L") ? 1.0 : -1.0;
          // Pusat busur berada di sisi kiri (L) atau kanan (R) robot
          const double cx = x - dir * r * std::sin(yaw);
          const double cy = y + dir * r * std::cos(yaw);
          const double phi0 = yaw - dir * M_PI / 2.0;
          const int n = std::max(1, static_cast<int>(std::ceil(r * ang / step)));
          for (int k = 1; k <= n; ++k) {
            const double phi = phi0 + dir * ang * k / n;
            Mark(cx + r * std::cos(phi), cy + r * std::sin(phi));
          }
          const double phi = phi0 + dir * ang;
          x = cx + r * std::cos(phi);
          y = cy + r * std::sin(phi);
          yaw += dir * ang;
        }
      }
    } catch (const std::exception & e) {
      err = std::string("format track.txt salah: ") + e.what();
      return false;
    }
    end_x_ = x;
    end_y_ = y;
    return true;
  }

  bool OnFloor(double x, double y) const
  {
    return std::fabs(x) < floor_size_ / 2.0 && std::fabs(y) < floor_size_ / 2.0;
  }

  // Tingkat keabuan di titik (x, y): 0.0 = hitam, 1.0 = putih
  double Gray(double x, double y) const
  {
    int i, j;
    if (!ToCell(x, y, i, j)) {return 1.0;}
    return grid_[static_cast<size_t>(j) * n_ + i] / 255.0;
  }

  // true jika titik (x, y) berada di atas garis hitam
  bool IsLine(double x, double y) const {return Gray(x, y) < 0.5;}

  int Size() const {return n_;}
  // Sel (i = kolom, j = baris dari atas); baris 0 = sisi +y lantai
  bool CellIsLine(int i, int j) const {return grid_[static_cast<size_t>(j) * n_ + i] < 128;}
  double EndX() const {return end_x_;}
  double EndY() const {return end_y_;}

private:
  bool ToCell(double x, double y, int & i, int & j) const
  {
    i = static_cast<int>(std::floor((x + floor_size_ / 2.0) / res_));
    j = static_cast<int>(std::floor((floor_size_ / 2.0 - y) / res_));
    return i >= 0 && j >= 0 && i < n_ && j < n_;
  }

  void Mark(double x, double y)
  {
    const int ci = static_cast<int>(std::floor((x + floor_size_ / 2.0) / res_));
    const int cj = static_cast<int>(std::floor((floor_size_ / 2.0 - y) / res_));
    const int rad = static_cast<int>(std::ceil(half_width_ / res_)) + 1;
    for (int dj = -rad; dj <= rad; ++dj) {
      for (int di = -rad; di <= rad; ++di) {
        const int i = ci + di, j = cj + dj;
        if (i < 0 || j < 0 || i >= n_ || j >= n_) {continue;}
        const double px = -floor_size_ / 2.0 + (i + 0.5) * res_;
        const double py = floor_size_ / 2.0 - (j + 0.5) * res_;
        if (std::hypot(px - x, py - y) <= half_width_) {
          grid_[static_cast<size_t>(j) * n_ + i] = 0;
        }
      }
    }
  }

  double floor_size_{8.0};
  int n_{2048};
  double res_{8.0 / 2048};
  double half_width_{0.015};
  double end_x_{0.0}, end_y_{0.0};
  std::vector<uint8_t> grid_;
};

}  // namespace lf_sim
