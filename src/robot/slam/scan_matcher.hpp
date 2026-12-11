#pragma once
// Lidar-pyyhkäisyn sovitus pistekarttaan (scan-to-map matching).
//
// LikelihoodField: pistejoukosta (kartan osumat maailmassa) ruudukko, jonka arvo on
//   etäisyys lähimpään pisteeseen [m], katkaistuna maxDistance:en. Bilineaarinen
//   interpolointi antaa jatkuvan arvon ja gradientin (Gauss–Newton tarvitsee).
// refine(): Gauss–Newton asennolle [x, y, yaw]: minimoi Σ ρ(d(T·p_i)) / σ² + prioritermi,
//   ρ = Huber (k = huberDistance). Priori = odometrian ennuste ja sen informaatio:
//   pitkällä tasaisella suoralla pyyhkäisy ei rajoita ajosuuntaista paikkaa (kaksi
//   yhdensuuntaista seinää), jolloin priori pitää sen odometrian mukaisena.
// search(): korrelatiivinen raakahaku (Olson 2009 -tyyppinen, yksi taso) ikkunasta,
//   pisteytys Σ exp(−d² / 2σ²). Silmukan sulkemiseen, kun virhe voi olla ~1 m:
//   Gauss–Newtonin konvergenssialue on vain ~käytävän puolileveys.
//
// Pisteet annetaan auton (taka-akselin) koordinaatistossa, asento maailmassa.

#include "../localization/distance_transform.hpp"
#include "../localization/pose2d.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <vector>

class LikelihoodField {
public:
    LikelihoodField(const std::vector<Point2D>& points, double resolution = 0.05, double maxDistance = 0.5)
        : res_(resolution), maxDistance_(maxDistance)
    {
        double minX = 1e18, minY = 1e18, maxX = -1e18, maxY = -1e18;
        for (const auto& p : points) {
            minX = std::min(minX, p.x), maxX = std::max(maxX, p.x);
            minY = std::min(minY, p.y), maxY = std::max(maxY, p.y);
        }
        if (points.empty()) minX = minY = maxX = maxY = 0.0;
        const double margin = maxDistance + 2 * res_;
        originX_ = minX - margin;
        originY_ = minY - margin;
        width_ = static_cast<int>(std::ceil((maxX - minX + 2 * margin) / res_)) + 1;
        height_ = static_cast<int>(std::ceil((maxY - minY + 2 * margin) / res_)) + 1;
        std::vector<bool> occupied(static_cast<size_t>(width_) * height_, false);
        for (const auto& p : points) {
            const int ix = static_cast<int>(std::floor((p.x - originX_) / res_));
            const int iy = static_cast<int>(std::floor((p.y - originY_) / res_));
            occupied[static_cast<size_t>(iy) * width_ + ix] = true;
        }
        distance_ = dt::euclidean(occupied, width_, height_);
        for (auto& d : distance_) d = std::min(d * res_, maxDistance_);
    }

    // Etäisyys [m] ja gradientti (gx, gy) [m/m]. Ruudukon ulkopuolella maxDistance, gradientti 0.
    double distance(double x, double y, double* gx = nullptr, double* gy = nullptr) const
    {
        // Solun (ix, iy) arvo on sen KESKIPISTEESSÄ: indeksikoordinaatti u = (x − origin)/res − 0.5.
        const double u = (x - originX_) / res_ - 0.5, v = (y - originY_) / res_ - 0.5;
        const int i0 = static_cast<int>(std::floor(u)), j0 = static_cast<int>(std::floor(v));
        if (i0 < 0 || j0 < 0 || i0 + 1 >= width_ || j0 + 1 >= height_) {
            if (gx) *gx = 0.0, *gy = 0.0;
            return maxDistance_;
        }
        const double fx = u - i0, fy = v - j0;
        const double d00 = at(i0, j0), d10 = at(i0 + 1, j0), d01 = at(i0, j0 + 1), d11 = at(i0 + 1, j0 + 1);
        if (gx) {
            *gx = ((d10 - d00) * (1 - fy) + (d11 - d01) * fy) / res_;
            *gy = ((d01 - d00) * (1 - fx) + (d11 - d10) * fx) / res_;
        }
        return (d00 * (1 - fx) + d10 * fx) * (1 - fy) + (d01 * (1 - fx) + d11 * fx) * fy;
    }

    double maxDistance() const { return maxDistance_; }

private:
    double at(int ix, int iy) const { return distance_[static_cast<size_t>(iy) * width_ + ix]; }

    double res_, maxDistance_;
    double originX_ = 0.0, originY_ = 0.0;
    int width_ = 0, height_ = 0;
    std::vector<double> distance_;
};

struct MatchConfig {
    double sigma = 0.05;          // [m] pisteen etäisyyden keskihajonta (lidar 0.02 + kartta)
    double huberDistance = 0.10;  // [m] tätä kauempana olevat pisteet painottuvat vähemmän
    double inlierDistance = 0.10; // [m] inlierFraction-raja
    // [m] tätä kauempana olevat pisteet jätetään pois (paino 0). Uudet seinänpätkät, joita
    // kartassa ei vielä ole, vetäisivät muuten asentoa kohti tunnetun seinän päätä
    // (havaittu 2026-12-11: ~3 cm / avainkehys taaksepäin, kulmavirhe kertyi mutkissa).
    double outlierDistance = 0.15;
    int iterations = 20;
};

struct MatchResult {
    Pose2D pose;
    double inlierFraction = 0.0;  // osuus pisteistä, joiden etäisyys < inlierDistance
    // Pyyhkäisyn informaatio ILMAN prioria (Σ w JᵀJ / σ²), järjestys [x, y, yaw].
    // Pienin ominaisarvo kertoo, rajoittaako pyyhkäisy asentoa kaikissa suunnissa.
    Eigen::Matrix3d scanInformation = Eigen::Matrix3d::Zero();
    double score = 0.0;           // search(): keskimääräinen pisteytys [0, 1]
};

// Gauss–Newton. prior = nullptr: ei prioria.
inline MatchResult refine(const LikelihoodField& field, const std::vector<Point2D>& points, Pose2D initial,
                          const Pose2D* prior = nullptr, const Eigen::Matrix3d& priorInformation = Eigen::Matrix3d::Zero(),
                          const MatchConfig& cfg = {})
{
    MatchResult r;
    Pose2D x = initial;
    const double inv2 = 1.0 / (cfg.sigma * cfg.sigma);
    for (int it = 0; it <= cfg.iterations; ++it) {
        Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
        Eigen::Vector3d g = Eigen::Vector3d::Zero();
        const double c = std::cos(x.yaw), s = std::sin(x.yaw);
        int inliers = 0;
        for (const auto& p : points) {
            const double qx = x.x + c * p.x - s * p.y, qy = x.y + s * p.x + c * p.y;
            double gx, gy;
            const double d = field.distance(qx, qy, &gx, &gy);
            if (d < cfg.inlierDistance) ++inliers;
            if (d >= cfg.outlierDistance) continue;  // ei kartassa (uusi alue) tai väärä vastine
            const double w = d <= cfg.huberDistance ? 1.0 : cfg.huberDistance / d;
            // ∂q/∂yaw = (−s·px − c·py, c·px − s·py)
            const Eigen::Vector3d J(gx, gy, gx * (-s * p.x - c * p.y) + gy * (c * p.x - s * p.y));
            H += w * inv2 * J * J.transpose();
            g += w * inv2 * J * d;
        }
        r.scanInformation = H;
        r.inlierFraction = points.empty() ? 0.0 : static_cast<double>(inliers) / points.size();
        if (it == cfg.iterations) break;
        if (prior) {
            const Eigen::Vector3d e(x.x - prior->x, x.y - prior->y, wrapAngle(x.yaw - prior->yaw));
            H += priorInformation;
            g += priorInformation * e;
        }
        H.diagonal() += Eigen::Vector3d::Constant(1e-6) + 1e-3 * H.diagonal();  // pieni LM-vaimennus
        const Eigen::Vector3d dx = -H.ldlt().solve(g);
        x.x += dx[0];
        x.y += dx[1];
        x.yaw = wrapAngle(x.yaw + dx[2]);
        if (dx.head<2>().norm() < 1e-4 && std::abs(dx[2]) < 1e-5) {
            // Vielä yksi kierros informaation ja inlier-osuuden laskemiseksi lopullisessa asennossa.
            it = cfg.iterations - 1;
        }
    }
    r.pose = x;
    return r;
}

// Raakahaku ikkunasta center ± (linearWindow, angularWindow), sitten refine ilman prioria.
inline MatchResult search(const LikelihoodField& field, const std::vector<Point2D>& points, Pose2D center,
                          double linearWindow, double angularWindow, double linearStep = 0.05,
                          double angularStep = 0.01, const MatchConfig& cfg = {})
{
    const double inv2s2 = 1.0 / (2.0 * 0.1 * 0.1);  // pisteytyksen leveys 0.1 m (laajempi kuin sigma)
    const int nl = static_cast<int>(std::round(linearWindow / linearStep));
    const int na = static_cast<int>(std::round(angularWindow / angularStep));
    // Harvennus raakahakuun: enintään ~150 pistettä.
    const size_t stride = std::max<size_t>(1, points.size() / 150);
    std::vector<Point2D> rotated;
    double bestScore = -1.0;
    Pose2D best = center;
    for (int ia = -na; ia <= na; ++ia) {
        const double yaw = center.yaw + ia * angularStep;
        const double c = std::cos(yaw), s = std::sin(yaw);
        rotated.clear();
        for (size_t k = 0; k < points.size(); k += stride)
            rotated.push_back({c * points[k].x - s * points[k].y, s * points[k].x + c * points[k].y});
        for (int ix = -nl; ix <= nl; ++ix)
            for (int iy = -nl; iy <= nl; ++iy) {
                const double tx = center.x + ix * linearStep, ty = center.y + iy * linearStep;
                double score = 0.0;
                for (const auto& q : rotated) {
                    const double d = field.distance(tx + q.x, ty + q.y);
                    score += std::exp(-d * d * inv2s2);
                }
                if (score > bestScore) {
                    bestScore = score;
                    best = {tx, ty, wrapAngle(yaw)};
                }
            }
    }
    MatchResult r = refine(field, points, best, nullptr, Eigen::Matrix3d::Zero(), cfg);
    r.score = rotated.empty() ? 0.0 : bestScore / rotated.size();
    return r;
}
