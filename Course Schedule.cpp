// 题目二：课程表
// 实现：朴素基线（每轮重算入度）、Kahn BFS 拓扑排序、DFS 三色环检测（递归）、DFS 三色环检测（迭代）
// 编译：g++ -O2 -std=c++17 "Course Schedule.cpp" -o course
// 运行：./course test            正确性测试
//       ./course bench           性能实验，结果以 CSV 输出
//       ./course chain_rec <n>   单独测试递归 DFS 在 n 门课链式依赖下的表现

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <queue>
#include <random>
#include <string>
#include <unordered_set>
#include <vector>

using namespace std;

using Clock = chrono::steady_clock;

static double nowMs() {
    return chrono::duration<double, milli>(Clock::now().time_since_epoch()).count();
}

// ops 记录扫描的边（或顶点）次数，用于解释时间差异
struct Stat {
    long long ops = 0;
};

// ---------------- 0. 朴素基线：每轮重新统计入度 ----------------
// 每一轮都从头扫描全部先修关系计算当前入度，再线性扫描找一个入度为 0 的课程。
// 共 n 轮，每轮 O(V+E)，总时间 O(V(V+E))。
bool canFinishNaive(int numCourses, const vector<vector<int>>& prerequisites, Stat* st = nullptr) {
    int n = numCourses;
    vector<char> removed(n, 0);
    vector<int> inDegree(n, 0);
    int finished = 0;

    while (true) {
        fill(inDegree.begin(), inDegree.end(), 0);
        // 重新统计剩余课程的入度
        for (const auto& edge : prerequisites) {
            int nextCourse = edge[0];
            int preCourse = edge[1];
            if (!removed[nextCourse] && !removed[preCourse]) {
                ++inDegree[nextCourse];
            }
            if (st) ++st->ops;
        }
        // 线性扫描找一个入度为 0 的课程
        int pick = -1;
        for (int i = 0; i < n; ++i) {
            if (st) ++st->ops;
            if (!removed[i] && inDegree[i] == 0) {
                pick = i;
                break;
            }
        }
        if (pick == -1) break;
        removed[pick] = 1;
        ++finished;
    }
    return finished == n;
}

// ---------------- 1. BFS 拓扑排序（Kahn 算法） ----------------
bool canFinishBFS(int numCourses, const vector<vector<int>>& prerequisites, Stat* st = nullptr) {
    // 构建邻接表与入度数组
    vector<vector<int>> graph(numCourses);
    vector<int> inDegree(numCourses, 0);

    for (const auto& edge : prerequisites) {
        int nextCourse = edge[0];
        int preCourse = edge[1];
        graph[preCourse].push_back(nextCourse);
        inDegree[nextCourse]++;
    }

    // 队列存储入度为0的节点
    queue<int> q;
    for (int i = 0; i < numCourses; i++) {
        if (inDegree[i] == 0) {
            q.push(i);
        }
    }

    // 统计已完成课程数
    int finishedCount = 0;
    while (!q.empty()) {
        int current = q.front();
        q.pop();
        finishedCount++;

        // 后继课程入度-1
        for (int next : graph[current]) {
            if (st) ++st->ops;
            inDegree[next]--;
            if (inDegree[next] == 0) {
                q.push(next);
            }
        }
    }

    // 全部课程完成则返回true
    return finishedCount == numCourses;
}

// ---------------- 2. DFS 环检测（三色标记，递归） ----------------
// 状态数组：0 未访问，1 访问中（在当前递归栈中），2 已完成
bool dfsCheck(int u, const vector<vector<int>>& graph, vector<int>& visitStatus, Stat* st) {
    visitStatus[u] = 1;
    for (int next : graph[u]) {
        if (st) ++st->ops;
        if (visitStatus[next] == 1) return false;               // 回边 → 有环
        if (visitStatus[next] == 0 && !dfsCheck(next, graph, visitStatus, st)) return false;
    }
    visitStatus[u] = 2;
    return true;
}

bool canFinishDFS(int numCourses, const vector<vector<int>>& prerequisites, Stat* st = nullptr) {
    // 构建邻接表
    vector<vector<int>> graph(numCourses);
    for (const auto& edge : prerequisites) {
        int nextCourse = edge[0];
        int preCourse = edge[1];
        graph[preCourse].push_back(nextCourse);
    }

    // 状态数组：0未访问 1访问中 2已完成
    vector<int> visitStatus(numCourses, 0);

    // 对每个未访问节点启动DFS
    for (int i = 0; i < numCourses; i++) {
        if (visitStatus[i] == 0) {
            if (!dfsCheck(i, graph, visitStatus, st)) {
                return false;
            }
        }
    }
    return true;
}

// ---------------- 3. DFS 环检测（三色标记，迭代） ----------------
// 用显式栈模拟递归，避免长链依赖时递归栈溢出
bool canFinishDFSIter(int numCourses, const vector<vector<int>>& prerequisites, Stat* st = nullptr) {
    vector<vector<int>> graph(numCourses);
    for (const auto& edge : prerequisites) {
        graph[edge[1]].push_back(edge[0]);
    }

    vector<int> visitStatus(numCourses, 0);
    // 栈元素：(顶点, 下一个待访问的邻接下标)
    vector<pair<int, int>> stk;

    for (int s = 0; s < numCourses; ++s) {
        if (visitStatus[s] != 0) continue;
        visitStatus[s] = 1;
        stk.push_back({s, 0});
        while (!stk.empty()) {
            int u = stk.back().first;
            int& idx = stk.back().second;
            if (idx < (int)graph[u].size()) {
                int next = graph[u][idx++];
                if (st) ++st->ops;
                if (visitStatus[next] == 1) return false;          // 回边 → 有环
                if (visitStatus[next] == 0) {
                    visitStatus[next] = 1;
                    stk.push_back({next, 0});
                }
            } else {
                visitStatus[u] = 2;
                stk.pop_back();
            }
        }
    }
    return true;
}

// ---------------- 测试与实验 ----------------
static int runTest(int id, int numCourses, const vector<vector<int>>& pre, bool expect, const char* desc) {
    Stat s0, s1, s2, s3;
    bool r0 = canFinishNaive(numCourses, pre, &s0);
    bool r1 = canFinishBFS(numCourses, pre, &s1);
    bool r2 = canFinishDFS(numCourses, pre, &s2);
    bool r3 = canFinishDFSIter(numCourses, pre, &s3);
    bool ok = (r0 == expect && r1 == expect && r2 == expect && r3 == expect);
    printf("Course test %d (%-30s): expect=%d naive=%d kahn=%d dfs=%d dfsIter=%d  %s\n",
           id, desc, (int)expect, (int)r0, (int)r1, (int)r2, (int)r3, ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}

static int testMode() {
    int fails = 0;
    fails += runTest(1, 2, {{1, 0}}, true, "example1 [1,0]");
    fails += runTest(2, 2, {{1, 0}, {0, 1}}, false, "example2 two-cycle");
    fails += runTest(3, 1, {}, true, "n=1 no prereq");
    fails += runTest(4, 3, {{1, 0}, {2, 1}}, true, "chain 0->1->2");
    fails += runTest(5, 2, {{0, 0}}, false, "self loop");
    fails += runTest(6, 3, {{1, 0}, {2, 1}, {0, 2}}, false, "three-cycle");
    fails += runTest(7, 5, {{1, 0}, {2, 1}, {4, 3}}, true, "disconnected DAG");
    fails += runTest(8, 4, {{1, 0}, {2, 1}, {3, 2}, {1, 3}}, false, "cycle with tail");

    // 随机交叉验证：4 种算法在随机图上结果一致
    mt19937_64 rng(20261231);
    int cross = 0;
    for (int t = 0; t < 60; ++t) {
        int n = 2 + (int)(rng() % 60);
        int m = (int)(rng() % (2 * n + 1));
        vector<vector<int>> pre;
        for (int i = 0; i < m; ++i) {
            int a = (int)(rng() % n);
            int b = (int)(rng() % n);
            if (a == b) continue;
            pre.push_back({a, b});
        }
        bool r0 = canFinishNaive(n, pre);
        bool r1 = canFinishBFS(n, pre);
        bool r2 = canFinishDFS(n, pre);
        bool r3 = canFinishDFSIter(n, pre);
        if (!(r0 == r1 && r1 == r2 && r2 == r3)) {
            printf("Random cross-check %d FAIL: naive=%d kahn=%d dfs=%d dfsIter=%d\n",
                   t, (int)r0, (int)r1, (int)r2, (int)r3);
            ++fails;
        } else {
            ++cross;
        }
    }
    printf("Random cross-check: %d/60 consistent\n", cross);
    printf("SUMMARY: %s (%d failures)\n", fails == 0 ? "ALL PASS" : "FAIL", fails);
    return fails;
}

static vector<vector<int>> randomDAG(int n, int m, mt19937_64& rng) {
    // 生成 n 门课、m 条先修关系的有向无环图：边 u -> v 满足 u < v
    vector<vector<int>> pre;
    unordered_set<long long> seen;
    if (n < 2) return pre;
    while ((int)pre.size() < m) {
        int u = (int)(rng() % (n - 1));
        int v = u + 1 + (int)(rng() % (n - 1 - u));
        long long key = (long long)u * n + v;
        if (seen.count(key)) continue;
        seen.insert(key);
        pre.push_back({v, u});  // [a,b] 表示 a 的先修是 b，即边 b -> a
    }
    return pre;
}

static vector<vector<int>> chainGraph(int n) {
    vector<vector<int>> pre;
    for (int i = 0; i + 1 < n; ++i) pre.push_back({i + 1, i});  // 0 -> 1 -> ... -> n-1
    return pre;
}

static double median(vector<double>& v) {
    sort(v.begin(), v.end());
    return v[v.size() / 2];
}

static void benchRow(const char* algo, int n, int m, const vector<vector<int>>& pre, int fnId, int runs) {
    vector<double> times;
    Stat st;
    for (int r = 0; r < runs; ++r) {
        Stat cur;
        double t0 = nowMs();
        bool ans = false;
        if (fnId == 0) ans = canFinishNaive(n, pre, &cur);
        else if (fnId == 1) ans = canFinishBFS(n, pre, &cur);
        else if (fnId == 2) ans = canFinishDFS(n, pre, &cur);
        else ans = canFinishDFSIter(n, pre, &cur);
        double t1 = nowMs();
        times.push_back(t1 - t0);
        st = cur;
        (void)ans;
    }
    printf("course,%s,%d,%d,%.3f,%lld\n", algo, n, m, median(times), st.ops);
}

static int benchMode() {
    printf("problem,algo,n,m,ms_median,ops\n");
    mt19937_64 rng(20261231);

    // (1) 随机 DAG：4 种算法对比（朴素基线在 n<=10000 时测量）
    const int sizesA[] = {1000, 2000, 5000, 10000};
    for (int n : sizesA) {
        int m = 2 * n;
        vector<vector<int>> pre = randomDAG(n, m, rng);
        if (n <= 5000) benchRow("Naive", n, m, pre, 0, 3);
        else benchRow("Naive", n, m, pre, 0, 1);
        benchRow("KahnBFS", n, m, pre, 1, 5);
        benchRow("DFS-Rec", n, m, pre, 2, 5);
        benchRow("DFS-Iter", n, m, pre, 3, 5);
    }

    // (2) 更大规模：Kahn 与两种 DFS
    const int sizesB[] = {20000, 50000, 100000, 200000};
    for (int n : sizesB) {
        int m = 2 * n;
        vector<vector<int>> pre = randomDAG(n, m, rng);
        benchRow("KahnBFS", n, m, pre, 1, 5);
        benchRow("DFS-Rec", n, m, pre, 2, 5);
        benchRow("DFS-Iter", n, m, pre, 3, 5);
    }

    // (3) 链式依赖：递归深度等于课程数，考察递归栈溢出风险
    const int chains[] = {5000, 10000, 20000, 50000, 100000, 200000};
    for (int n : chains) {
        vector<vector<int>> pre = chainGraph(n);
        benchRow("KahnBFS", n, n - 1, pre, 1, 3);
        benchRow("DFS-Iter", n, n - 1, pre, 3, 3);
    }
    return 0;
}

static int chainRecMode(int n) {
    vector<vector<int>> pre = chainGraph(n);
    Stat st;
    double t0 = nowMs();
    bool ans = canFinishDFS(n, pre, &st);
    double t1 = nowMs();
    printf("chain_rec n=%d ans=%d ms=%.3f ops=%lld\n", n, (int)ans, t1 - t0, st.ops);
    return 0;
}

int main(int argc, char** argv) {
    string mode = (argc > 1) ? argv[1] : "test";
    if (mode == "bench") return benchMode();
    if (mode == "chain_rec") return chainRecMode(argc > 2 ? atoi(argv[2]) : 10000);
    return testMode();
}
