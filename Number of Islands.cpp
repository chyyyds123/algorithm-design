// 题目一：岛屿数量
// 实现：朴素基线（逐格独立搜索）、DFS、BFS、并查集（路径压缩 + 按秩合并）
// 编译：g++ -O2 -std=c++17 "Number of Islands.cpp" -o islands
// 运行：./islands test    正确性测试（含题目示例与边界用例）
//       ./islands bench   性能实验，结果以 CSV 输出到标准输出

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <numeric>
#include <queue>
#include <random>
#include <string>
#include <vector>

using namespace std;

using Grid = vector<vector<char>>;
using Clock = chrono::steady_clock;

static double nowMs() {
    return chrono::duration<double, milli>(Clock::now().time_since_epoch()).count();
}

// 统一的操作计数：visited 记录检查过的格子数，ops 记录入队/合并等基本操作次数
struct Stat {
    long long visited = 0;
    long long ops = 0;
};

// ---------------- 0. 朴素基线：逐格独立搜索 ----------------
// 对每个陆地格子单独做一次 BFS 求出它所在的连通块，只有当该格是
// 连通块中行优先序最小的格子时才计数。最坏（全陆地）复杂度 O((mn)^2)。
int numIslandsNaive(const Grid& grid, Stat* st = nullptr) {
    if (grid.empty() || grid[0].empty()) return 0;

    int rows = (int)grid.size();
    int cols = (int)grid[0].size();
    vector<int> stamp(rows * cols, 0);   // 时间戳数组，代替每次清空的 visited
    int cur = 0;
    int islands = 0;
    vector<int> q;
    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};

    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            if (grid[i][j] != '1') continue;

            ++cur;
            q.clear();
            int start = i * cols + j;
            stamp[start] = cur;
            q.push_back(start);
            bool smallest = true;

            for (size_t h = 0; h < q.size(); ++h) {
                int id = q[h];
                if (id < start) smallest = false;
                int r = id / cols;
                int c = id % cols;
                if (st) ++st->visited;

                for (int k = 0; k < 4; ++k) {
                    int nr = r + dr[k];
                    int nc = c + dc[k];
                    if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                    if (grid[nr][nc] != '1') continue;
                    int nid = nr * cols + nc;
                    if (stamp[nid] == cur) continue;
                    stamp[nid] = cur;
                    q.push_back(nid);
                }
            }
            if (smallest) ++islands;
            if (st) ++st->ops;
        }
    }
    return islands;
}

// ---------------- 1. 深度优先搜索 ----------------
int numIslandsDFS(Grid& grid, Stat* st = nullptr) {
    // 空网格直接返回 0
    if (grid.empty() || grid[0].empty()) return 0;

    int rows = (int)grid.size();    // 网格行数
    int cols = (int)grid[0].size(); // 网格列数

    // 定义DFS递归函数：把 (r,c) 所在的整片陆地全部标记为水 '0'
    function<void(int, int)> dfs = [&](int r, int c) {
        // 越界 或 当前是水 → 直接返回
        if (r < 0 || r >= rows || c < 0 || c >= cols || grid[r][c] == '0')
            return;

        grid[r][c] = '0'; // 标记为已访问
        if (st) ++st->visited;

        // 向 上下左右 四个方向继续搜索
        dfs(r - 1, c); // 上
        dfs(r + 1, c); // 下
        dfs(r, c - 1); // 左
        dfs(r, c + 1); // 右
    };

    int islands = 0; // 岛屿数量计数器

    // 遍历整个网格
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            // 发现一块未被访问的陆地 → 岛屿+1，并把整片陆地沉掉
            if (grid[i][j] == '1') {
                ++islands;
                dfs(i, j);
            }
        }
    }
    return islands;
}

// ---------------- 2. 广度优先搜索 ----------------
int numIslandsBFS(Grid& grid, Stat* st = nullptr) {
    if (grid.empty() || grid[0].empty()) return 0;

    int rows = (int)grid.size();
    int cols = (int)grid[0].size();

    // 上下左右四个方向偏移量
    const vector<pair<int, int>> directions = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};

    // BFS 函数：从起点 (startR, startC) 开始扩散，淹没整片陆地
    auto bfs = [&](int startR, int startC) {
        queue<pair<int, int>> q;
        q.push({startR, startC});
        grid[startR][startC] = '0'; // 入队即标记为已访问

        // 队列不为空就继续扩散
        while (!q.empty()) {
            // 取出队首坐标
            pair<int, int> curr = q.front();
            q.pop();
            int r = curr.first;
            int c = curr.second;
            if (st) ++st->visited;

            // 遍历四个方向
            for (size_t k = 0; k < directions.size(); ++k) {
                int dr = directions[k].first;
                int dc = directions[k].second;
                int nr = r + dr; // 新行
                int nc = c + dc; // 新列

                // 新坐标合法且是陆地 → 标记并入队
                if (nr >= 0 && nr < rows && nc >= 0 && nc < cols && grid[nr][nc] == '1') {
                    grid[nr][nc] = '0';
                    q.push({nr, nc});
                    if (st) ++st->ops;
                }
            }
        }
    };

    int islands = 0;

    // 遍历网格，遇到陆地就BFS
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            if (grid[i][j] == '1') {
                ++islands;
                bfs(i, j);
            }
        }
    }
    return islands;
}

// ---------------- 3. 并查集 ----------------
class UnionFind {
public:
    explicit UnionFind(int n) : parent(n), rank_(n, 0), count(n) {
        iota(parent.begin(), parent.end(), 0);
    }

    // 路径压缩查找
    int find(int x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    }

    // 按秩合并：合并成功返回 true，集合总数减 1
    bool unite(int a, int b) {
        a = find(a);
        b = find(b);
        if (a == b) return false;
        if (rank_[a] < rank_[b]) swap(a, b);
        parent[b] = a;
        if (rank_[a] == rank_[b]) ++rank_[a];
        --count;
        return true;
    }

    void setCount(int c) { count = c; }
    int getCount() const { return count; }

private:
    vector<int> parent;
    vector<int> rank_;
    int count;
};

int numIslandsUnionFind(const Grid& grid, Stat* st = nullptr) {
    if (grid.empty() || grid[0].empty()) return 0;

    int rows = (int)grid.size();
    int cols = (int)grid[0].size();
    int total = rows * cols; // 网格总格子数
    UnionFind uf(total);

    // 第一步：统计所有陆地数量
    int landCount = 0;
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            if (grid[i][j] == '1') {
                ++landCount;
                if (st) ++st->visited;
            }
        }
    }
    uf.setCount(landCount);

    // 第二步：遍历陆地，把相邻陆地合并（只需向右、向下两个方向）
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            if (grid[i][j] == '1') {
                int idx = i * cols + j; // 二维坐标转一维索引

                // 向右合并
                if (j + 1 < cols && grid[i][j + 1] == '1') {
                    if (st) ++st->ops;
                    uf.unite(idx, i * cols + (j + 1));
                }
                // 向下合并
                if (i + 1 < rows && grid[i + 1][j] == '1') {
                    if (st) ++st->ops;
                    uf.unite(idx, (i + 1) * cols + j);
                }
            }
        }
    }

    return uf.getCount();
}

// ---------------- 测试与实验 ----------------
static Grid makeGrid(const vector<string>& rows) {
    Grid g;
    for (const string& s : rows) g.emplace_back(s.begin(), s.end());
    return g;
}

static Grid randomGrid(int rows, int cols, double pLand, mt19937_64& rng) {
    uniform_real_distribution<double> uni(0.0, 1.0);
    Grid g(rows, vector<char>(cols, '0'));
    for (int i = 0; i < rows; ++i)
        for (int j = 0; j < cols; ++j)
            if (uni(rng) < pLand) g[i][j] = '1';
    return g;
}

static int runTest(int id, const Grid& g, int expect, const char* desc) {
    Grid a = g, b = g, c = g;
    int r1 = numIslandsNaive(g);
    int r2 = numIslandsDFS(a);
    int r3 = numIslandsBFS(b);
    int r4 = numIslandsUnionFind(c);
    bool ok = (r1 == expect && r2 == expect && r3 == expect && r4 == expect);
    printf("Islands test %d (%-34s): expect=%d naive=%d dfs=%d bfs=%d uf=%d  %s\n",
           id, desc, expect, r1, r2, r3, r4, ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}

static int testMode() {
    int fails = 0;
    // 题目示例与边界用例
    fails += runTest(1, makeGrid({"11110", "11010", "11000", "00000"}), 1, "example1 4x5 connected");
    fails += runTest(2, makeGrid({"11000", "11000", "00100", "00011"}), 3, "example2 4x5 three islands");
    fails += runTest(3, makeGrid({"0"}), 0, "1x1 water");
    fails += runTest(4, makeGrid({"1"}), 1, "1x1 land");
    fails += runTest(5, makeGrid({"11", "11"}), 1, "2x2 all land");
    fails += runTest(6, makeGrid({"10101"}), 3, "1x5 three single cells");
    fails += runTest(7, makeGrid({"1", "0", "1", "1"}), 2, "4x1 column");
    fails += runTest(8, makeGrid({"00000", "00000"}), 0, "2x5 all water");

    // 随机交叉验证：4 种算法结果必须一致
    mt19937_64 rng(20261231);
    int cross = 0;
    for (int t = 0; t < 30; ++t) {
        int r = 1 + (int)(rng() % 40);
        int c = 1 + (int)(rng() % 40);
        double p = 0.2 + 0.6 * ((rng() % 100) / 100.0);
        Grid g = randomGrid(r, c, p, rng);
        int r1 = numIslandsNaive(g);
        Grid a = g, b = g, cc = g;
        int r2 = numIslandsDFS(a);
        int r3 = numIslandsBFS(b);
        int r4 = numIslandsUnionFind(cc);
        if (!(r1 == r2 && r2 == r3 && r3 == r4)) {
            printf("Random cross-check %d FAIL: naive=%d dfs=%d bfs=%d uf=%d\n", t, r1, r2, r3, r4);
            ++fails;
        } else {
            ++cross;
        }
    }
    printf("Random cross-check: %d/30 consistent\n", cross);
    printf("SUMMARY: %s (%d failures)\n", fails == 0 ? "ALL PASS" : "FAIL", fails);
    return fails;
}

struct BenchRow {
    const char* problem;
    const char* algo;
    int n;
    double ms;
    long long visited;
    long long ops;
};

static double median(vector<double>& v) {
    sort(v.begin(), v.end());
    return v[v.size() / 2];
}

static void benchRow(const char* algo, const Grid& base, int n, int fnId, int runs) {
    vector<double> times;
    Stat st;
    for (int r = 0; r < runs; ++r) {
        Grid g = base;          // 拷贝网格不计入算法时间
        Stat cur;
        double t0 = nowMs();
        int ans = 0;
        if (fnId == 0) ans = numIslandsNaive(g, &cur);
        else if (fnId == 1) ans = numIslandsDFS(g, &cur);
        else if (fnId == 2) ans = numIslandsBFS(g, &cur);
        else ans = numIslandsUnionFind(g, &cur);
        double t1 = nowMs();
        times.push_back(t1 - t0);
        st = cur;
        (void)ans;
    }
    printf("islands,%s,%d,%.3f,%lld,%lld\n", algo, n, median(times), st.visited, st.ops);
}

static int benchMode() {
    printf("problem,algo,n,ms_median,visited,ops\n");
    mt19937_64 rng(20261231);

    // (1) 随机陆地概率 0.5 的网格，考察规模扩展
    const int sizes[] = {200, 500, 1000, 1500, 2000};
    for (int n : sizes) {
        Grid g = randomGrid(n, n, 0.5, rng);
        int runs = (n <= 1000) ? 5 : 3;
        benchRow("Naive", g, n, 0, (n <= 1000) ? 3 : 1);
        benchRow("DFS", g, n, 1, runs);
        benchRow("BFS", g, n, 2, runs);
        benchRow("UnionFind", g, n, 3, runs);
    }

    // (2) 全陆地最坏情况：朴素基线退化为平方级
    const int worst[] = {60, 80, 100, 120, 150};
    for (int n : worst) {
        Grid g(n, vector<char>(n, '1'));
        benchRow("Naive", g, n, 0, 3);
        if (n <= 100) benchRow("DFS", g, n, 1, 3);
        benchRow("BFS", g, n, 2, 3);
        benchRow("UnionFind", g, n, 3, 3);
    }
    return 0;
}

int main(int argc, char** argv) {
    string mode = (argc > 1) ? argv[1] : "test";
    if (mode == "bench") return benchMode();
    return testMode();
}
