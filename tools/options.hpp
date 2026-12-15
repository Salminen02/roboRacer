#pragma once
// Komentorivi työkaluille: nimetyt valitsimet ("--nimi arvo" tai "--lippu") ja nimettömät
// argumentit (tiedostot) missä järjestyksessä tahansa. Tuntematon valitsin, puuttuva arvo tai
// virheellinen luku tulostaa käyttöohjeen ja lopettaa koodilla 2.

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <map>
#include <string>
#include <vector>

class Options {
public:
    Options(int argc, char** argv, std::string usage, const std::vector<std::string>& valued,
            const std::vector<std::string>& flags, size_t maxPositional)
        : usage_(std::move(usage))
    {
        const auto in = [](const std::vector<std::string>& v, const std::string& s) {
            return std::find(v.begin(), v.end(), s) != v.end();
        };
        for (int i = 1; i < argc; ++i) {
            const std::string a = argv[i];
            if (in(flags, a)) {
                values_[a] = "";
            } else if (in(valued, a)) {
                if (i + 1 >= argc) fail(a + ": arvo puuttuu");
                values_[a] = argv[++i];
            } else if (a.rfind("--", 0) == 0) {
                fail("tuntematon valitsin " + a);
            } else {
                positional_.push_back(a);
            }
        }
        if (positional_.size() > maxPositional) fail("liikaa argumentteja: " + positional_[maxPositional]);
    }

    bool has(const std::string& name) const { return values_.count(name) > 0; }
    std::string text(const std::string& name, const std::string& fallback) const
    {
        const auto it = values_.find(name);
        return it == values_.end() ? fallback : it->second;
    }
    double number(const std::string& name, double fallback) const
    {
        if (!has(name)) return fallback;
        const std::string v = text(name, "");
        char* end = nullptr;
        const double x = std::strtod(v.c_str(), &end);
        if (v.empty() || *end != '\0') fail(name + ": ei ole luku: " + v);
        return x;
    }
    std::string positional(size_t i, const std::string& fallback) const
    {
        return i < positional_.size() ? positional_[i] : fallback;
    }

    [[noreturn]] void fail(const std::string& message) const
    {
        std::cerr << message << "\nKäyttö: " << usage_ << '\n';
        std::exit(2);
    }

private:
    std::string usage_;
    std::map<std::string, std::string> values_;
    std::vector<std::string> positional_;
};
