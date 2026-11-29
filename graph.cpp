#include <iostream>
#include <vector>
#include <climits>
#include <string>
#include <stdexcept>
#include <utility>
#include <queue>

using namespace std;

enum class Color { WHITE, GRAY, BLACK };

class Vertex {
public:
    int id;
    Color color;
    int d;                      // Discovery time (DFS) / Distance (BFS)
    int f;                      // Finish time (DFS)
    Vertex* pi;                 // Predecessor pointer
    vector<Vertex*> neighbors;  // Adjacency list

    Vertex(int id)
        : id(id), color(Color::WHITE), d(INT_MAX), f(0), pi(nullptr) {}

    void reset() {
        color = Color::WHITE;
        d = INT_MAX;
        f = 0;
        pi = nullptr;
    }
};

class Graph {
private:
    bool isDirected;
    vector<Vertex*> vertices;

    void resetAllVertices() const {
        for (const auto& v : vertices) {
            v->reset();
        }
    }

    Graph(int numVertices, bool directed) : isDirected(directed) {
        for (int i = 0; i < numVertices; i++) {
            vertices.push_back(new Vertex(i));
        }
    }

public:
    Graph(Graph&& other) noexcept
        : isDirected(other.isDirected), vertices(move(other.vertices)) {}

    // Disable accidental shallow copies
    Graph(const Graph&) = delete;
    Graph& operator=(const Graph&) = delete;

    ~Graph() {
        for (auto v : vertices) {
            delete v;
        }
    }

    void addEdge(int u, int v) {
        vertices[u]->neighbors.push_back(vertices[v]);
        if (!isDirected) {
            vertices[v]->neighbors.push_back(vertices[u]);
        }
    }

    void addDirectedEdge(int u, int v) {
        vertices[u]->neighbors.push_back(vertices[v]);
    }

    // 1. Conversions
    static Graph fromAdjList(const vector<vector<int>>& list, bool directed);
    static Graph fromAdjMatrix(const vector<vector<int>>& matrix, bool directed);
    static Graph fromIncidenceMatrix(const vector<vector<int>>& inc, bool directed);

    vector<vector<int>> toAdjList() const;
    vector<vector<int>> toAdjMatrix() const;
    vector<vector<int>> toIncidenceMatrix() const;
    void printAdjList() const;

    // 2 & 3. Traversals & Topo Sort
    void BFS(int start) const;
    void DFS() const;
    void DFSVisit(Vertex* u, int& t)const;
    vector<int> topologicalSort() const;
    void DFSVisitForTopoSort(Vertex* u, int& t, vector<int>& topoOrder) const;

    // 4. Transpose
    Graph transposeUsingList() const;
    vector<vector<int>> transposeUsingMatrix() const;

    // 5, 6, 9. Connectivity
    vector<vector<int>> getSCCs() const;
    vector<vector<int>> getConnectedComponents() const;
    string classifyConnectivity() const;

    // 7 & 8. Degrees
    void printDirectedDegrees() const;
    void printUndirectedDegrees() const;
};

Graph Graph::fromAdjList(const vector<vector<int>>& list, bool directed) {
    if (list.empty()) {
        throw invalid_argument("Graph must have at least one vertex.");
    }

    Graph g(list.size(), directed);
    for (int u = 0; u < (int)list.size(); ++u) {
        for (int v : list[u]) {
            g.addDirectedEdge(u, v);
        }
    }
    return g;
}

Graph Graph::fromAdjMatrix(const vector<vector<int>>& matrix, bool directed) {
    if (matrix.empty()) {
        throw invalid_argument("Graph must have at least one vertex.");
    }

    Graph g(matrix.size(), directed);
    for (int u = 0; u < (int)matrix.size(); ++u) {
        for (int v = 0; v < (int)matrix[u].size(); ++v) {
            if (matrix[u][v] != 0) {
                g.addDirectedEdge(u, v);
            }
        }
    }
    return g;
}

Graph Graph::fromIncidenceMatrix(const vector<vector<int>>& inc, bool directed) {
    if (inc.empty()) {
        throw invalid_argument("Graph must have at least one vertex.");
    }

    int numVertices = inc.size();
    int numEdges = inc[0].size();
    Graph g(numVertices, directed);

    for (int j = 0; j < numEdges; ++j) {
        int u = -1, v = -1;
        for (int i = 0; i < numVertices; ++i) {
            if (directed) {
                if (inc[i][j] == 1) u = i;
                else if (inc[i][j] == -1) v = i;
            } else {
                if (inc[i][j] == 1) {
                    if (u == -1) u = i;
                    else v = i;
                }
            }
        }
        if (u != -1 && v != -1) {
            if (directed) g.addDirectedEdge(u, v);
            else g.addEdge(u, v);
        }
    }
    return g;
}

vector<vector<int>> Graph::toAdjList() const {
    vector<vector<int>> adjList(vertices.size());
    for (const auto& v : vertices) {
        for (const auto& neighbor : v->neighbors) {
            adjList[v->id].push_back(neighbor->id);
        }
    }
    return adjList;
}

vector<vector<int>> Graph::toAdjMatrix() const {
    vector<vector<int>> adjMatrix(vertices.size(), vector<int>(vertices.size(), 0));
    for (const auto& v : vertices) {
        for (const auto& neighbor : v->neighbors) {
            adjMatrix[v->id][neighbor->id] = 1;
        }
    }
    return adjMatrix;
}

vector<vector<int>> Graph::toIncidenceMatrix() const {
    int numVertices = vertices.size();
    vector<pair<int, int>> edges;

    for (const auto& v : vertices) {
        for (const auto& neighbor : v->neighbors) {
            // Avoid counting undirected edges twice
            if (isDirected || v->id < neighbor->id) {
                edges.push_back({v->id, neighbor->id});
            }
        }
    }

    vector<vector<int>> incMatrix(numVertices, vector<int>(edges.size(), 0));
    for (int col = 0; col < (int)edges.size(); ++col) {
        int u = edges[col].first;
        int v = edges[col].second;
        incMatrix[u][col] = 1;
        incMatrix[v][col] = isDirected ? -1 : 1;
    }
    return incMatrix;
}

void Graph::printAdjList() const {
    for (const auto& v : vertices) {
        cout << v->id << ": ";
        for (const auto& neighbor : v->neighbors) {
            cout << neighbor->id << " ";
        }
        cout << endl;
    }
}

void Graph::BFS(int start)const{
    if(start<0 || start>=(int)vertices.size()){
        throw invalid_argument("Start vertex is out of bounds.");
    }
    resetAllVertices();
    Vertex* s = vertices[start];
    s->color = Color::GRAY;
    s->d = 0;
    s->pi = nullptr;
    queue<Vertex*> Q;
    Q.push(s);
    while(!Q.empty()){
        Vertex* u = Q.front();
        Q.pop();
        for(Vertex* v : u->neighbors){
            if(v->color == Color::WHITE){
                v->color = Color::GRAY;
                v->d = u->d + 1;
                v->pi = u;
                Q.push(v);
            }
        }
        u->color = Color::BLACK;
    }

}

void Graph::DFSVisit(Vertex* u, int& t)const{
    t++;
    u->d = t;
    u->color = Color::GRAY;

    for(Vertex* v: u->neighbors){
        if(v->color == Color::WHITE){
            v->pi= u;
            DFSVisit(v,t);
        }
    }
    u->color = Color::BLACK;
    t++;
    u->f = t;
}

void Graph::DFS()const{
    resetAllVertices();
    int time = 0;
    for(Vertex* u : vertices){
        if(u->color == Color::WHITE){
            DFSVisit(u,time);
        }
    }
    for (Vertex* u : vertices) {
        cout << "Vertex " << u->id << " -> d: " << u->d << ", f: " << u->f << endl;
    }
}

void Graph::DFSVisitForTopoSort(Vertex* u, int& t, vector<int>& topoOrder) const {
    t++;
    u->d = t;
    u->color = Color::GRAY;

    for (Vertex* v : u->neighbors) {
        if (v->color == Color::WHITE) {
            v->pi = u;
            DFSVisitForTopoSort(v, t, topoOrder);
        }
    }
    u->color = Color::BLACK;
    t++;
    u->f = t;
    topoOrder.push_back(u->id);
}
vector<int> Graph::topologicalSort() const{
    if(isDirected == false){
        throw logic_error("Topological sort is only applicable to directed graphs.");
    }
    int time = 0;

    vector<int> topoOrder;
    resetAllVertices();
    for(Vertex* u : vertices){
        if(u->color == Color::WHITE){
            DFSVisitForTopoSort(u,time,topoOrder);
        }
    }

}
int main() {
    vector<vector<int>> adjList = {
        {1, 2},
        {0, 2},
        {0, 1, 3},
        {2}
    };

    Graph g = Graph::fromAdjList(adjList, false);
    cout << "Original Adj List:\n";
    g.printAdjList();

    // Round-trip test: AdjList -> IncidenceMatrix -> Graph -> AdjList
    auto inc = g.toIncidenceMatrix();
    Graph g2 = Graph::fromIncidenceMatrix(inc, false);
    cout << "\nAfter Incidence Matrix Round-Trip:\n";
    g2.printAdjList();



    return 0;
}