#include "ch.h"
#include <chrono>

// real driven length of a path, in km
double pathKm(const Graph& g, const vector<int>& p) {
    double m = 0;
    for (size_t i = 0; i + 1 < p.size(); i++)
        m += haversine(g.lat[p[i]], g.lon[p[i]], g.lat[p[i+1]], g.lon[p[i+1]]);
    return m / 1000.0;
}

struct Bucket {
    int count = 0;
    double sD = 0, sA = 0, sC = 0;      // sum of settled nodes
    double tD = 0, tA = 0, tC = 0;      // sum of query time (us)
};

int main() {
    const int PAIRS = 5000;             // more pairs = more filled buckets
    const int MAXKM = 20;               // buckets: 0-1, 1-2, ... , 19-20 km
    Graph g = loadOSM("data/mysuru.json");
    cout << "Nodes: " << g.n << "\nBuilding CH...\n";
    CH ch; ch.build(g);

    vector<Bucket> b(MAXKM);
    mt19937 rng(2026);
    auto us = [](chrono::steady_clock::time_point a) {
        return chrono::duration<double, micro>(chrono::steady_clock::now() - a).count();
    };

    for (int i = 0; i < PAIRS; i++) {
        int s = rng() % g.n, t = rng() % g.n;

        auto a = chrono::steady_clock::now();
        Result d = shortest(g, s, t, false); double td = us(a);
        if (d.cost == -1) continue;                      // no path

        a = chrono::steady_clock::now();
        Result r = shortest(g, s, t, true);  double ta = us(a);
        a = chrono::steady_clock::now();
        Result c = ch.query(s, t);           double tc = us(a);

        int k = (int)pathKm(g, d.path);
        if (k >= MAXKM) continue;
        Bucket& x = b[k];
        x.count++;
        x.sD += d.settled; x.sA += r.settled; x.sC += c.settled;
        x.tD += td;        x.tA += ta;        x.tC += tc;
    }

    ofstream csv("results_by_distance.csv");
    csv << "km_from,km_to,pairs,dijkstra_nodes,astar_nodes,ch_nodes,"
           "dijkstra_us,astar_us,ch_us\n";
    cout << "\nDistance(km) | Pairs | Nodes settled: Dijkstra / A* / CH\n";
    for (int k = 0; k < MAXKM; k++) {
        if (!b[k].count) continue;                       // skip empty buckets
        auto& x = b[k]; double n = x.count;
        cout << k << "-" << k + 1 << " km | " << x.count << " | "
             << x.sD / n << " / " << x.sA / n << " / " << x.sC / n << "\n";
        csv << k << "," << k + 1 << "," << x.count << ","
            << x.sD / n << "," << x.sA / n << "," << x.sC / n << ","
            << x.tD / n << "," << x.tA / n << "," << x.tC / n << "\n";
    }
    cout << "\nSaved results_by_distance.csv\n";
}
