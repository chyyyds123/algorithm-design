// 题目三：网络延迟时间
// 实现：朴素 Dijkstra（线性扫描）、堆优化 Dijkstra、Bellman-Ford、SPFA、Floyd-Warshall
// 编译：g++ -O2 -std=c++17 "Network Delay Time.cpp" -o delay
// 运行：./delay test    正确性测试
//       ./delay bench   性能实验，结果以 CSV 输出到标准输出

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <functional>
#include <queue>
#include <random>
#include <string>
#include <utility>
#include <vector>

using namespace std;

using Clock = chrono::steady_clock;
const int INF = 1000000000;

static double nowMs() {
    return chrono::duration<double, milli>(Clock::now().time_since_epoch()).count();
}

// ops 记录边扫描（或线性扫描）次数，用于解释时间差异
struct Stat {
    long long ops = 0;
};

using Edges = vector<array<int, 3>>;  // 每条边 {u, v, w}

// ---------------- 0. 朴素 Dijkstra：线性扫描取最小 ----------------
int networkDelayTimeNaive(const Edges& times, int n, int k, Stat* st = nullptr) {
    vector<vector<pair<int, int>>> graph(n + 1);
    for (const auto& e : times) {
        graph[e[0]].push_back({e[1], e[2]});
    }

    vector<int> dist(n + 1, INF);
    vector<char> done(n + 1, 0);
    dist[k] = 0;

    for (int iter = 1; iter <= n; ++iter) {
        // 线性扫描：在未确定的节点中找距离最小者
        int u = -1;
        for (int v = 1; v <= n; ++v) {
            if (st) ++st->ops;
            if (!done[v] && (u == -1 || dist[v] < dist[u])) u = v;
        }
        if (u == -1 || dist[u] == INF) break;
        done[u] = 1;

        // 松弛 u 的所有出边
        for (const auto& edge : graph[u]) {
            if (st) ++st->ops;
            int v = edge.first;
            int w = edge.second;
            if (dist[v] > dist[u] + w) dist[v] = dist[u] + w;
        }
    }

    int maxTime = 0;
    for (int i = 1; i <= n; ++i) {
        if (dist[i] == INF) return -1;
        maxTime = max(maxTime, dist[i]);
    }
    return maxTime;
}

// ---------------- 1. 堆优化 Dijkstra ----------------
int networkDelayTimeDijkstra(const Edges& times, int n, int k, Stat* st = nullptr) {
    // 构建邻接表：graph[u] 存储 (v, 权重)
    vector<vector<pair<int, int>>> graph(n + 1);
    for (const auto& e : times) {
        int from = e[0], to = e[1], t = e[2];
        graph[from].push_back(make_pair(to, t));
    }

    // 距离数组：dist[i] 表示从k到i的最短距离
    vector<int> dist(n + 1, INF);
    dist[k] = 0;

    // 优先队列（小根堆）：存储 (距离, 节点)
    priority_queue<pair<int, int>, vector<pair<int, int>>, greater<pair<int, int>>> pq;
    pq.push(make_pair(0, k));

    while (!pq.empty()) {
        // 取出当前距离最小的节点
        pair<int, int> current = pq.top();
        pq.pop();
        int d = current.first;
        int u = current.second;

        // 如果当前记录的距离已经不是最短距离，跳过
        if (d > dist[u]) continue;

        // 遍历所有邻接节点，进行松弛
        for (const auto& edge : graph[u]) {
            if (st) ++st->ops;
            int v = edge.first;
            int w = edge.second;
            if (dist[v] > dist[u] + w) {
                dist[v] = dist[u] + w;
                pq.push(make_pair(dist[v], v));
            }
        }
    }

    // 找出最长的最短路径，若有节点不可达则返回-1
    int maxTime = 0;
    for (int i = 1; i <= n; ++i) {
        if (dist[i] == INF) return -1;
        maxTime = max(maxTime, dist[i]);
    }
    return maxTime;
}

// ---------------- 2. Bellman-Ford ----------------
int networkDelayTimeBellmanFord(const Edges& times, int n, int k, Stat* st = nullptr) {
    // 距离数组初始化
    vector<int> dist(n + 1, INF);
    dist[k] = 0;

    // 进行 n-1 轮松弛操作
    for (int round = 1; round < n; ++round) {
        bool updated = false;
        for (const auto& e : times) {
            if (st) ++st->ops;
            int from = e[0], to = e[1], t = e[2];
            // 松弛：如果能更新距离则更新
            if (dist[from] != INF && dist[to] > dist[from] + t) {
                dist[to] = dist[from] + t;
                updated = true;
            }
        }
        // 没有更新则提前退出
        if (!updated) break;
    }

    // 统计结果
    int maxTime = 0;
    for (int i = 1; i <= n; ++i) {
        if (dist[i] == INF) return -1;
        maxTime = max(maxTime, dist[i]);
    }
    return maxTime;
}

// ---------------- 3. SPFA（朴素 FIFO 版）：只把被松弛的点放入普通队列 ----------------
int networkDelayTimeSPFAFIFO(const Edges& times, int n, int k, Stat* st = nullptr) {
    vector<vector<pair<int, int>>> graph(n + 1);
    for (const auto& e : times) {
        graph[e[0]].push_back({e[1], e[2]});
    }

    vector<int> dist(n + 1, INF);
    vector<char> inQueue(n + 1, 0);
    queue<int> q;
    dist[k] = 0;
    q.push(k);
    inQueue[k] = 1;

    while (!q.empty()) {
        int u = q.front();
        q.pop();
        inQueue[u] = 0;

        for (const auto& edge : graph[u]) {
            if (st) ++st->ops;
            int v = edge.first;
            int w = edge.second;
            if (dist[v] > dist[u] + w) {
                dist[v] = dist[u] + w;
                if (!inQueue[v]) {
                    q.push(v);
                    inQueue[v] = 1;
                }
            }
        }
    }

    int maxTime = 0;
    for (int i = 1; i <= n; ++i) {
        if (dist[i] == INF) return -1;
        maxTime = max(maxTime, dist[i]);
    }
    return maxTime;
}

// ---------------- 3. SPFA：Bellman-Ford 的队列优化 ----------------
int networkDelayTimeSPFA(const Edges& times, int n, int k, Stat* st = nullptr) {
    vector<vector<pair<int, int>>> graph(n + 1);
    for (const auto& e : times) {
        graph[e[0]].push_back({e[1], e[2]});
    }

    vector<int> dist(n + 1, INF);
    vector<char> inQueue(n + 1, 0);
    deque<int> q;
    dist[k] = 0;
    q.push_back(k);
    inQueue[k] = 1;

    while (!q.empty()) {
        int u = q.front();
        q.pop_front();
        inQueue[u] = 0;

        for (const auto& edge : graph[u]) {
            if (st) ++st->ops;
            int v = edge.first;
            int w = edge.second;
            if (dist[v] > dist[u] + w) {
                dist[v] = dist[u] + w;
                if (!inQueue[v]) {
                    // SLF 优化：新距离小于队头时插到队头
                    if (!q.empty() && dist[v] < dist[q.front()]) q.push_front(v);
                    else q.push_back(v);
                    inQueue[v] = 1;
                }
            }
        }
    }

    int maxTime = 0;
    for (int i = 1; i <= n; ++i) {
        if (dist[i] == INF) return -1;
        maxTime = max(maxTime, dist[i]);
    }
    return maxTime;
}

// ---------------- 4. Floyd-Warshall ----------------
int networkDelayTimeFloyd(const Edges& times, int n, int k, Stat* st = nullptr) {
    // 初始化距离矩阵
    vector<vector<int>> dis(n + 1, vector<int>(n + 1, INF));

    // 自己到自己的距离为0
    for (int i = 1; i <= n; ++i)
        dis[i][i] = 0;

    // 根据边信息初始化矩阵（重边取较小者）
    for (const auto& e : times)
        dis[e[0]][e[1]] = min(dis[e[0]][e[1]], e[2]);

    // 三层循环：中间节点 -> 起点 -> 终点
    for (int mid = 1; mid <= n; ++mid)
        for (int i = 1; i <= n; ++i)
            for (int j = 1; j <= n; ++j) {
                if (st) ++st->ops;
                if (dis[i][mid] != INF && dis[mid][j] != INF)
                    dis[i][j] = min(dis[i][j], dis[i][mid] + dis[mid][j]);
            }

    // 从源点k到所有节点的最长时间
    int maxTime = 0;
    for (int i = 1; i <= n; ++i) {
        if (dis[k][i] == INF) return -1;
        maxTime = max(maxTime, dis[k][i]);
    }
    return maxTime;
}

// ---------------- 测试与实验 ----------------
static int runTest(int id, const Edges& times, int n, int k, int expect, const char* desc) {
    Stat s0, s1, s2, s3, s4, s5;
    int r0 = networkDelayTimeNaive(times, n, k, &s0);
    int r1 = networkDelayTimeDijkstra(times, n, k, &s1);
    int r2 = networkDelayTimeBellmanFord(times, n, k, &s2);
    int r3 = networkDelayTimeSPFA(times, n, k, &s3);
    int r4 = networkDelayTimeFloyd(times, n, k, &s4);
    int r5 = networkDelayTimeSPFAFIFO(times, n, k, &s5);
    bool ok = (r0 == expect && r1 == expect && r2 == expect && r3 == expect && r4 == expect && r5 == expect);
    printf("Delay test %d (%-30s): expect=%d naive=%d dijkstra=%d bf=%d spfa=%d spfaFIFO=%d floyd=%d  %s\n",
           id, desc, expect, r0, r1, r2, r3, r5, r4, ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}

static int testMode() {
    int fails = 0;
    fails += runTest(1, {{2, 1, 1}, {2, 3, 1}, {3, 4, 1}}, 4, 2, 2, "example1 n=4 k=2");
    fails += runTest(2, {{1, 2, 1}}, 2, 1, 1, "example2 n=2 k=1");
    fails += runTest(3, {{1, 2, 1}}, 2, 2, -1, "example3 unreachable");
    fails += runTest(4, {{1, 2, 1}, {1, 3, 2}, {2, 3, 1}}, 3, 1, 2, "example4 two paths");
    fails += runTest(5, {}, 1, 1, 0, "n=1 single node");
    fails += runTest(6, {{1, 2, 5}, {1, 2, 1}, {2, 3, 1}}, 3, 1, 2, "duplicate edge");
    fails += runTest(7, {{1, 1, 3}, {1, 2, 4}}, 2, 1, 4, "self loop");

    // 随机交叉验证：5 种算法结果必须一致
    mt19937_64 rng(20261231);
    int cross = 0;
    for (int t = 0; t < 40; ++t) {
        int n = 2 + (int)(rng() % 30);
        int m = (int)(rng() % (4 * n + 1));
        Edges edges;
        for (int i = 0; i < m; ++i) {
            int u = 1 + (int)(rng() % n);
            int v = 1 + (int)(rng() % n);
            int w = 1 + (int)(rng() % 100);
            edges.push_back({u, v, w});
        }
        int k = 1 + (int)(rng() % n);
        int r0 = networkDelayTimeNaive(edges, n, k);
        int r1 = networkDelayTimeDijkstra(edges, n, k);
        int r2 = networkDelayTimeBellmanFord(edges, n, k);
        int r3 = networkDelayTimeSPFA(edges, n, k);
        int r4 = networkDelayTimeFloyd(edges, n, k);
        int r5 = networkDelayTimeSPFAFIFO(edges, n, k);
        if (!(r0 == r1 && r1 == r2 && r2 == r3 && r3 == r4 && r4 == r5)) {
            printf("Random cross-check %d FAIL: naive=%d dijkstra=%d bf=%d spfa=%d floyd=%d fifo=%d\n",
                   t, r0, r1, r2, r3, r4, r5);
            ++fails;
        } else {
            ++cross;
        }
    }
    printf("Random cross-check: %d/40 consistent\n", cross);
    printf("SUMMARY: %s (%d failures)\n", fails == 0 ? "ALL PASS" : "FAIL", fails);
    return fails;
}

static double median(vector<double>& v) {
    sort(v.begin(), v.end());
    return v[v.size() / 2];
}

static void benchRow(const char* algo, const Edges& edges, int n, int k, int fnId, int runs) {
    vector<double> times;
    Stat st;
    for (int r = 0; r < runs; ++r) {
        Stat cur;
        double t0 = nowMs();
        int ans = 0;
        if (fnId == 0) ans = networkDelayTimeNaive(edges, n, k, &cur);
        else if (fnId == 1) ans = networkDelayTimeDijkstra(edges, n, k, &cur);
        else if (fnId == 2) ans = networkDelayTimeBellmanFord(edges, n, k, &cur);
        else if (fnId == 3) ans = networkDelayTimeSPFA(edges, n, k, &cur);
        else if (fnId == 5) ans = networkDelayTimeSPFAFIFO(edges, n, k, &cur);
        else ans = networkDelayTimeFloyd(edges, n, k, &cur);
        double t1 = nowMs();
        times.push_back(t1 - t0);
        st = cur;
        (void)ans;
    }
    printf("delay,%s,%d,%d,%.3f,%lld\n", algo, n, (int)edges.size(), median(times), st.ops);
}

static Edges randomGraph(int n, int m, mt19937_64& rng) {
    Edges edges;
    edges.reserve(m);
    for (int i = 0; i < m; ++i) {
        int u = 1 + (int)(rng() % n);
        int v = 1 + (int)(rng() % n);
        int w = 1 + (int)(rng() % 1000);
        edges.push_back({u, v, w});
    }
    return edges;
}

// SPFA 最坏情况构造：0 -> i 权 2(n-i)（i=1..n-1），i -> i-1 权 0（i=2..n-1）
// 源点 0 先以递减距离把 1..n-1 依次入队，随后每个 i 的改进沿链回传，导致 O(n^2) 次松弛
static Edges spfaWorstGraph(int n) {
    Edges edges;
    for (int i = 1; i < n; ++i) edges.push_back({0, i, 2 * (n - i)});
    for (int i = 2; i < n; ++i) edges.push_back({i, i - 1, 0});
    return edges;
}

static int benchMode() {
    printf("problem,algo,n,m,ms_median,ops\n");
    mt19937_64 rng(20261231);

    // (1) 中小规模：5 种算法对比（Floyd 只测到 n=500）
    const int sizesA[] = {100, 200, 500, 1000, 2000, 5000};
    for (int n : sizesA) {
        Edges edges = randomGraph(n, 4 * n, rng);
        int k = 1;
        benchRow("NaiveDijkstra", edges, n, k, 0, (n <= 2000) ? 5 : 3);
        benchRow("HeapDijkstra", edges, n, k, 1, 5);
        benchRow("BellmanFord", edges, n, k, 2, (n <= 1000) ? 5 : 3);
        benchRow("SPFA-SLF", edges, n, k, 3, 5);
        benchRow("SPFA-FIFO", edges, n, k, 5, 5);
        if (n <= 500) benchRow("Floyd", edges, n, k, 4, (n <= 200) ? 5 : 3);
    }

    // (2) 大规模稀疏图：堆优化 Dijkstra 与 SPFA
    const int sizesB[] = {20000, 50000, 100000, 200000};
    for (int n : sizesB) {
        Edges edges = randomGraph(n, 4 * n, rng);
        int k = 1;
        if (n == 20000) benchRow("NaiveDijkstra", edges, n, k, 0, 1);
        benchRow("HeapDijkstra", edges, n, k, 1, 5);
        benchRow("SPFA-SLF", edges, n, k, 3, 5);
    }

    // (3) SPFA 最坏情况构造图
    const int worst[] = {1000, 2000, 4000, 8000};
    for (int n : worst) {
        Edges edges = spfaWorstGraph(n);
        int k = 0;
        benchRow("HeapDijkstra", edges, n, k, 1, 3);
        benchRow("BellmanFord", edges, n, k, 2, (n <= 4000) ? 3 : 1);
        benchRow("SPFA-SLF", edges, n, k, 3, 3);
        benchRow("SPFA-FIFO", edges, n, k, 5, 3);
    }
    return 0;
}

int main(int argc, char** argv) {
    string mode = (argc > 1) ? argv[1] : "test";
    if (mode == "bench") return benchMode();
    return testMode();
}
