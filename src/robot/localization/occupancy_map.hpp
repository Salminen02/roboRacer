#pragma once
// Partikkelisuotimen kartta: ruudukko, jossa jokaisella solulla on etäisyys lähimpään
// esteeseen (Euclidean distance transform, EDT). Säteenheitto tehdään "ray marching"
// -menetelmällä: säteellä hypätään aina lähimmän esteen etäisyyden verran, joten
// avoimessa tilassa askelia tarvitaan vähän (tyypillisesti 5–20 / säde).
//
// Koordinaatit: solu (ix, iy) kattaa alueen [originX + ix·res, +res) × [originY + iy·res, +res).
// Kartta rakennetaan seinäjanoista (track_walls.hpp). Oikeassa autossa kartta tulisi
// SLAMista (map_server: PGM + YAML); silloin tarvitaan vain toinen rakentaja.

#include "distance_transform.hpp"
#include "track_walls.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <limits>
#include <vector>

class OccupancyMap {
public:
    // margin [m]: tyhjää tilaa seinien ympärillä, jotta säteet päättyvät kartalla.
    static OccupancyMap fromWalls(const std::vector<walls::Segment>& segments, double resolution = 0.05,
                                  double margin = 1.0)
    {
        OccupancyMap map;
        map.res_ = resolution;
        double minX = 1e9, minY = 1e9, maxX = -1e9, maxY = -1e9;
        for (const auto& s : segments)
            for (const auto& p : {s.a, s.b}) {
                minX = std::min(minX, p.x), maxX = std::max(maxX, p.x);
                minY = std::min(minY, p.y), maxY = std::max(maxY, p.y);
            }
        map.originX_ = minX - margin;
        map.originY_ = minY - margin;
        map.width_ = static_cast<int>(std::ceil((maxX - minX + 2 * margin) / resolution));
        map.height_ = static_cast<int>(std::ceil((maxY - minY + 2 * margin) / resolution));

        // Rasterointi: solu on varattu, jos sen keskipiste on alle thickness/2 jostain janasta.
        // Tehdään janan ympäristön soluille (ei koko kartalle), joten rakennus on nopea.
        std::vector<bool> occupied(static_cast<size_t>(map.width_) * map.height_, false);
        const double halfT = walls::thickness / 2;
        for (const auto& s : segments) {
            const int x0 = map.cellX(std::min(s.a.x, s.b.x) - halfT), x1 = map.cellX(std::max(s.a.x, s.b.x) + halfT);
            const int y0 = map.cellY(std::min(s.a.y, s.b.y) - halfT), y1 = map.cellY(std::max(s.a.y, s.b.y) + halfT);
            for (int iy = std::max(0, y0); iy <= std::min(map.height_ - 1, y1); ++iy)
                for (int ix = std::max(0, x0); ix <= std::min(map.width_ - 1, x1); ++ix)
                    if (distanceToSegment(map.centerX(ix), map.centerY(iy), s) <= halfT)
                        occupied[map.index(ix, iy)] = true;
        }
        map.distance_ = dt::euclidean(occupied, map.width_, map.height_);
        for (auto& d : map.distance_) d *= resolution;  // soluista metreiksi
        return map;
    }

    // ROSin map_server-kartasta (YAML + PGM, esim. SLAMin kartoituskierrokselta).
    // Varattu = pikselin todennäköisyys > occupied_thresh (negate 0: p = (255 − v) / 255).
    // Tuntematon (ei nähty) käsitellään vapaana: säteet päättyvät seiniin ennen sitä.
    // Tukee vain P5-PGM:ää ja origin-yaw = 0 (kuten Slam::writeMapServer kirjoittaa).
    // Palauttaa tyhjän kartan (width 0), jos luku epäonnistuu.
    static OccupancyMap fromMapServer(const std::string& yamlPath)
    {
        OccupancyMap map;
        std::ifstream yaml(yamlPath);
        std::string line, image;
        double occupiedThresh = 0.65, originYaw = 0.0;
        int negate = 0;
        while (std::getline(yaml, line)) {
            line = line.substr(0, line.find('#'));
            const auto colon = line.find(':');
            if (colon == std::string::npos) continue;
            const std::string key = trim(line.substr(0, colon)), value = trim(line.substr(colon + 1));
            if (key == "image") image = value;
            else if (key == "resolution") map.res_ = std::stod(value);
            else if (key == "occupied_thresh") occupiedThresh = std::stod(value);
            else if (key == "negate") negate = std::stoi(value);
            else if (key == "origin") {
                std::string v = value;
                for (char& c : v) if (c == '[' || c == ']' || c == ',') c = ' ';
                std::istringstream(v) >> map.originX_ >> map.originY_ >> originYaw;
            }
        }
        if (image.empty() || std::abs(originYaw) > 1e-9) return {};
        if (image[0] != '/') {
            const auto slash = yamlPath.rfind('/');
            if (slash != std::string::npos) image = yamlPath.substr(0, slash + 1) + image;
        }
        std::ifstream pgm(image, std::ios::binary);
        std::string magic;
        int maxValue = 0;
        pgm >> magic >> map.width_ >> map.height_ >> maxValue;
        pgm.get();  // yksi välilyönti otsakkeen jälkeen
        if (magic != "P5" || maxValue != 255 || map.width_ <= 0 || map.height_ <= 0) return {};
        std::vector<unsigned char> pixels(static_cast<size_t>(map.width_) * map.height_);
        pgm.read(reinterpret_cast<char*>(pixels.data()), static_cast<std::streamsize>(pixels.size()));
        if (!pgm) return {};
        std::vector<bool> occupied(pixels.size());
        for (int iy = 0; iy < map.height_; ++iy)      // PGM:n rivi 0 = ylin (suurin y)
            for (int ix = 0; ix < map.width_; ++ix) {
                const double v = pixels[static_cast<size_t>(map.height_ - 1 - iy) * map.width_ + ix] / 255.0;
                occupied[map.index(ix, iy)] = (negate ? v : 1.0 - v) > occupiedThresh;
            }
        map.distance_ = dt::euclidean(occupied, map.width_, map.height_);
        for (auto& d : map.distance_) d *= map.res_;
        return map;
    }

    // Etäisyys lähimpään esteeseen [m]. Kartan ulkopuolella 0 (= este), jolloin säde pysähtyy.
    double distance(double x, double y) const
    {
        const int ix = cellX(x), iy = cellY(y);
        if (ix < 0 || iy < 0 || ix >= width_ || iy >= height_) return 0.0;
        return distance_[index(ix, iy)];
    }

    // Säteen pituus [m] pisteestä (x, y) suuntaan angle [rad], enintään maxRange.
    double rayCast(double x, double y, double angle, double maxRange) const
    {
        const double c = std::cos(angle), s = std::sin(angle);
        // Osuma = piste on varatussa solussa (etäisyys 0; vapaan solun etäisyys on ≥ res).
        // Hyppy d voi viedä jopa solun verran esteen sisään, koska d on mitattu solun
        // keskipisteestä eikä pisteestä. Siksi viimeinen hyppy puolitetaan: ilman tätä
        // säteet olivat keskimäärin 2.5 cm liian pitkiä (verrattu Gazeboon 2026-12-11).
        const double hitThreshold = 0.5 * res_;
        auto occupied = [&](double t) { return distance(x + t * c, y + t * s) < hitThreshold; };
        double t = 0.0, previous = 0.0;
        while (t < maxRange) {
            const double d = distance(x + t * c, y + t * s);
            if (d < hitThreshold) {
                double lo = previous, hi = t;  // lo vapaa, hi varattu
                for (int i = 0; i < 4; ++i) {  // 4 puolitusta: ≤ res/16 ≈ 3 mm
                    const double mid = 0.5 * (lo + hi);
                    (occupied(mid) ? hi : lo) = mid;
                }
                return hi;
            }
            previous = t;
            t += std::max(d, hitThreshold);
        }
        return maxRange;
    }

    int width() const { return width_; }
    int height() const { return height_; }
    double resolution() const { return res_; }

private:
    int cellX(double x) const { return static_cast<int>(std::floor((x - originX_) / res_)); }
    int cellY(double y) const { return static_cast<int>(std::floor((y - originY_) / res_)); }
    double centerX(int ix) const { return originX_ + (ix + 0.5) * res_; }
    double centerY(int iy) const { return originY_ + (iy + 0.5) * res_; }
    size_t index(int ix, int iy) const { return static_cast<size_t>(iy) * width_ + ix; }

    static std::string trim(const std::string& s)
    {
        const auto a = s.find_first_not_of(" \t\r'\""), b = s.find_last_not_of(" \t\r'\"");
        return a == std::string::npos ? std::string{} : s.substr(a, b - a + 1);
    }

    static double distanceToSegment(double x, double y, const walls::Segment& s)
    {
        const double dx = s.b.x - s.a.x, dy = s.b.y - s.a.y;
        const double len2 = dx * dx + dy * dy;
        const double t = len2 > 0 ? std::clamp(((x - s.a.x) * dx + (y - s.a.y) * dy) / len2, 0.0, 1.0) : 0.0;
        return std::hypot(x - s.a.x - t * dx, y - s.a.y - t * dy);
    }

    double res_ = 0.05, originX_ = 0.0, originY_ = 0.0;
    int width_ = 0, height_ = 0;
    std::vector<double> distance_;
};
