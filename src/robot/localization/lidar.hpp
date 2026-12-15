#pragma once
// 2D-lidar: määrittely (LidarSpec), yksi mittaus (LidarScan) ja simuloitu lidar omaan
// simulaatioon (SimulatedLidar).
//
// Malli: Hokuyo UST-10LX (F1TENTH-auton vakiolidar): 270°, 1081 sädettä (0.25°), 40 Hz,
// 0.06–10 m. Säteet ovat järjestyksessä vastapäivään: kulma_i = angleMin + i·angleStep
// auton koordinaatistossa (0 = eteenpäin, + = vasemmalle), kuten sensor_msgs/LaserScan.
// Gazebon lidar käyttää constants.py:n arvoja; model_consistency tarkistaa, että ne ovat samat.
//
// Kiinnitys: mountOffset metriä TAKA-AKSELIN edellä auton keskilinjalla (= base_link + 0.10 m).
// Korkeutta ei mallinneta 2D:ssä; Gazebossa lidar on 0.16 m korkeudella, seinät 0.30 m.

#include "../../track.hpp"
#include "track_walls.hpp"

#include <cmath>
#include <limits>
#include <random>
#include <vector>

struct LidarSpec {
    int beams = 1081;
    double angleMin = -2.356194490192345;  // [rad] −135°
    double angleStep = 0.004363323129985824;  // [rad] 0.25°
    double rangeMin = 0.06, rangeMax = 10.0;  // [m]
    double rate = 40.0;                       // [Hz]
    double rangeNoise = 0.02;                 // [m] keskihajonta
    double mountOffset = 0.25;                // [m] taka-akselin edellä

    double angle(int i) const { return angleMin + i * angleStep; }
};

// Yksi pyyhkäisy. ranges[i] = etäisyys [m]; ei osumaa = +inf (kuten Gazebo).
struct LidarScan {
    double stamp = 0.0;  // [s]
    std::vector<double> ranges;
};

// Omaan simulaatioon: säteet leikataan tarkasti seinien pintoja vasten (ei karttaruudukkoa),
// joten partikkelisuotimen kartan diskretointi näkyy siinä mallivirheenä kuten oikeasti.
// Seinä = kaksi pintaa keskilinjan molemmin puolin (± thickness/2), kuten Gazebon
// laatikkoseinät. Huom: pelkkä keskilinja ei riitä: lähes seinän suuntainen säde voi
// kulkea keskilinjan ohi, vaikka osuu seinän pintaan (havaittu 2026-12-11, virheet ~4 m).
class SimulatedLidar {
public:
    explicit SimulatedLidar(LidarSpec spec = {}, unsigned seed = 2) : spec_(spec), rng_(seed)
    {
        // Pinnat yhtenäisinä murtoviivoina: kärkipistettä siirretään naapurijanojen
        // keskimääräisen normaalin suuntaan. Jos jokainen jana siirrettäisiin erikseen,
        // kaarteen ulkoreunalle jäisi rakoja, joista säteet pääsisivät läpi.
        const auto segments = walls::segments();
        const int n = walls::segmentsPerSide;
        for (int side = 0; side < 2; ++side) {
            const walls::Segment* loop = &segments[side * n];  // suljettu: loop[i].b == loop[i+1].a
            auto unitNormal = [&](int i) {
                const auto& s = loop[(i + n) % n];
                const double len = std::hypot(s.b.x - s.a.x, s.b.y - s.a.y);
                return track::Point{-(s.b.y - s.a.y) / len, (s.b.x - s.a.x) / len};
            };
            for (const double sign : {1.0, -1.0}) {
                auto vertex = [&](int i) {  // kärki i = janan i alkupiste
                    const track::Point n0 = unitNormal(i - 1), n1 = unitNormal(i);
                    track::Point m{n0.x + n1.x, n0.y + n1.y};
                    const double mlen = std::hypot(m.x, m.y);
                    // Miter-pituus: siirto normaalin suunnassa pysyy thickness/2:na.
                    const double scale = sign * walls::thickness / 2 / ((m.x * n1.x + m.y * n1.y) / mlen) / mlen;
                    return track::Point{loop[(i + n) % n].a.x + scale * m.x, loop[(i + n) % n].a.y + scale * m.y};
                };
                for (int i = 0; i < n; ++i) surfaces_.push_back({vertex(i), vertex(i + 1)});
            }
        }
    }

    // Pyyhkäisy taka-akselin paikasta (px, py) ja suunnasta yaw.
    LidarScan scan(double px, double py, double yaw, double stamp)
    {
        LidarScan out;
        out.stamp = stamp;
        out.ranges.resize(spec_.beams);
        const double ox = px + spec_.mountOffset * std::cos(yaw);
        const double oy = py + spec_.mountOffset * std::sin(yaw);
        for (int i = 0; i < spec_.beams; ++i) {
            const double a = yaw + spec_.angle(i);
            double r = cast(ox, oy, std::cos(a), std::sin(a));
            if (r < spec_.rangeMax) r += spec_.rangeNoise * normal_(rng_);
            out.ranges[i] = (r >= spec_.rangeMax || r < spec_.rangeMin) ? std::numeric_limits<double>::infinity() : r;
        }
        return out;
    }

    const LidarSpec& spec() const { return spec_; }

private:
    // Lähin leikkaus säteen (o + t·d, t ≥ 0) ja seinäpintojen kanssa.
    double cast(double ox, double oy, double dx, double dy) const
    {
        double best = spec_.rangeMax;
        for (const auto& s : surfaces_) {
            const double ex = s.b.x - s.a.x, ey = s.b.y - s.a.y;
            const double denom = dx * ey - dy * ex;
            if (std::abs(denom) < 1e-12) continue;  // yhdensuuntaiset
            const double wx = s.a.x - ox, wy = s.a.y - oy;
            const double t = (wx * ey - wy * ex) / denom;  // matka säteellä
            const double u = (wx * dy - wy * dx) / denom;  // paikka janalla [0, 1]
            if (t >= 0.0 && t < best && u >= 0.0 && u <= 1.0) best = t;
        }
        return best;
    }

    LidarSpec spec_;
    std::mt19937 rng_;
    std::normal_distribution<double> normal_{0.0, 1.0};
    std::vector<walls::Segment> surfaces_;
};
