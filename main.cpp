    #include <iostream>
    #include <vector>
    #include <string>
    #include <fstream>
    #include <queue>
    #include <algorithm>
    #include <limits>
    #include <set>

    using namespace std;

    struct mapa
    {
    int alto;
    int ancho;
    vector<bool> libre;
    };

    struct NodoAStar {
        int celda;
        int t;       // instante (= g en este problema)
        int f;       // t + h[celda]
        int padre;   // índice del padre en el vector 'nodos' (-1 si es el origen)
    };

    struct Agente {
        int origen;
        int destino;
    };

    struct restriccion { int celda; int t;int desde = -1; };
    struct conflicto { int a1, a2, celda, t, desde;};

    struct NodoCBS {

        vector<vector<restriccion>> restricciones; // restricciones de cada robot
        vector<vector<int>> caminos; // caminos de cada robot
        int coste; // costo total de los caminos

    };


    bool leerMapa(string nombre, mapa& m);
    bool leeragentes(string nombre, const mapa& m, vector<Agente>& agentes);
    bool primerconflicto(const vector<vector<int>>& caminos, conflicto& c);
    bool prohibidos(const vector<restriccion>& r, int desde, const NodoAStar& n);
    bool crearHija(const mapa& m, const vector<Agente>& agentes, const NodoCBS& padre,
               int robot, const restriccion& r, NodoCBS& hija);
    bool cbs(const mapa& m, const vector<Agente>& agentes, vector<vector<int>>& solucion);


    vector<int> vecinos(const mapa& m, int celda);
    vector<int> distanciasBFS(const mapa& m, int meta);   // -1 en celdas inalcanzables
    vector<int> aEstrella(const mapa& m, int origen, int destino, const vector<int>& h,const vector<restriccion>& restricciones); // devuelve el camino: la celda en t = 0, 1, 2...; vacío si no hay solución
    NodoCBS crearRaiz(const mapa& m, const vector<Agente>& agentes);

    int posicion(const vector<int>& camino, int t);

    bool leerMapa(string nombre, mapa& m) {

     ifstream f(nombre);
     if (!f) return false;

     f >> m.alto >> m.ancho;
     m.libre.assign(m.alto * m.ancho, false);   // todas las celdas a "pared"

     for (int fila = 0; fila < m.alto; fila++)
        for (int col = 0; col < m.ancho; col++) {
            int valor;
            f >> valor;
            m.libre[ fila * m.ancho + col ] = ( valor == 4 ); // índice de la celda; ¿es camino?
        }
     return true;
    }


   bool prohibidos(const vector<restriccion>& r, int desde, const NodoAStar& n) {
    for (const auto& p : r) {
        if (p.desde == -1 && p.celda == n.celda && p.t == n.t)
            return true;                                   // de vértice
        if (p.desde != -1 && p.desde == desde && p.celda == n.celda && p.t == n.t)
            return true;                                   // de arista
    }
    return false;
}


    vector<int> vecinos(const mapa& m, int celda) {
        vector<int> v;
        int fila = celda / m.ancho;
        int col = celda % m.ancho;

        // Comprobar celdas adyacentes
        if (fila > 0 && m.libre[(fila - 1) * m.ancho + col])
            v.push_back((fila - 1) * m.ancho + col);
        if (fila < m.alto - 1 && m.libre[(fila + 1) * m.ancho + col])
            v.push_back((fila + 1) * m.ancho + col);
        if (col > 0 && m.libre[fila * m.ancho + col - 1])
            v.push_back(fila * m.ancho + col - 1);
        if (col < m.ancho - 1 && m.libre[fila * m.ancho + col + 1])
            v.push_back(fila * m.ancho + col + 1);

        return v;
    }

    bool leeragentes(string nombre, const mapa& m, vector<Agente>& agentes) {

         ifstream f(nombre);
    if (!f) return false;

    int n;
    if (!(f >> n) || n < 0) return false;

    vector<Agente> nuevos(n);

    for (int i = 0; i < n; ++i) {
        int filaOrigen, colOrigen, filaDestino, colDestino;

        if (!(f >> filaOrigen >> colOrigen >> filaDestino >> colDestino))
            return false;

        nuevos[i].origen = filaOrigen * m.ancho + colOrigen;
        nuevos[i].destino = filaDestino * m.ancho + colDestino;
    }

    agentes.swap(nuevos);
    return true;
    }

    int posicion(const vector<int>& camino, int t) {
    if ( camino.size() > t  ) return camino[t];      // t está dentro del camino
    return camino.back();                 // ya terminó: sigue en su meta
    }

    bool primerconflicto(const vector<vector<int>>& caminos, conflicto& c){
        
     int tFin = 0;   // instante final del camino más largo
     for (const auto& cam : caminos)
        tFin = max(tFin, (int)cam.size() - 1);

      for (int t = 0; t <= tFin; t++)
        for (int i = 0; i < caminos.size(); i++)
            for (int j = i + 1; j < caminos.size(); j++) {     // cada par una sola vez
                int pi = posicion(caminos[i], t);
                int pj = posicion(caminos[j], t);

                // Vértice: los dos en la misma celda
                if ( pi == pj ) {
                    c = {i, j, pi, t, -1};
                    return true;
                }

                // Arista: se intercambian entre t-1 y t (solo si t > 0)
                if (t > 0) {
                    int pi_ant = posicion(caminos[i], t - 1);
                    int pj_ant = posicion(caminos[j], t - 1);
                    if ( pi == pj_ant && pj == pi_ant ) {
                        c = {i, j, pi, t, pi_ant};   // i va de pi_ant a pi
                        return true;
                    }
                }
            }
      return false;        


    }

    vector<int> distanciasBFS(const mapa& m, int meta){



        vector<int> distancias(m.alto * m.ancho, -1);  // Inicializar todas las distancias a -1
        if (!m.libre[meta]) return distancias;         // Si la meta no es libre, retornar

        queue<int> q;
        q.push(meta);
        distancias[meta] = 0;

        while (!q.empty()) {
            int celdaActual = q.front();
            q.pop();

            for (int vecino : vecinos(m, celdaActual)) {
                if (distancias[vecino] == -1) {  // Si no ha sido visitado
                    distancias[vecino] = distancias[celdaActual] + 1;
                    q.push(vecino);
                }
            }
        }

        return distancias;
    } 

    vector<int> aEstrella(const mapa& m, int origen, int destino, const vector<int>& h,const vector<restriccion>& restricciones) {


    int ultimaenmeta = -1; 
    int tmax = 0; 
    for (const restriccion& r : restricciones){
        if (r.desde == -1 &&r.celda == destino && r.t > ultimaenmeta) {
            ultimaenmeta = r.t;
        }
        if (r.t > tmax) {
            tmax = r.t;
        }
    }
    int tLimite = tmax + m.alto * m.ancho; 
    
    vector<NodoAStar> nodos;                 // todos los nodos creados (para reconstruir)
    priority_queue<pair<int,int>, vector<pair<int,int>>, greater<>> abiertos;
                                             // pares (f, índice en 'nodos'); saca el menor f
    set<pair<int,int>> cerrados;             // estados (celda, t) ya expandidos
             // T_max = 0 por ahora

    nodos.push_back({origen, 0, h[origen], -1});
    abiertos.push({nodos[0].f, 0});

    while (!abiertos.empty()) {
        int idx = abiertos.top().second;
        abiertos.pop();
        NodoAStar actual = nodos[idx];

        if (cerrados.count({actual.celda, actual.t})) continue;   // ya expandido
        cerrados.insert({ actual.celda, actual.t });

        if (actual.celda == destino && actual.t > ultimaenmeta) {
            
            vector<int> camino;
            while (idx != -1) {
                camino.push_back(nodos[idx].celda);
                idx = nodos[idx].padre;
            }
            reverse(camino.begin(), camino.end());
            return camino;
        }

        if (actual.t >= tLimite) continue;     // límite de tiempo

        vector<int> sucesores = vecinos(m, actual.celda);
        if (actual.t < tLimite) sucesores.push_back(actual.celda);  // esperar
        

        for (int s : sucesores) {
            NodoAStar nuevo = { s, actual.t + 1, actual.t + 1 + h[s], idx };
            if (prohibidos(restricciones, actual.celda, nuevo)) continue;
            nodos.push_back(nuevo);
            abiertos.push({nuevo.f, (int)nodos.size() - 1});
          
        }
     
      
    }
        return {};   // no hay camino


    }

    NodoCBS crearRaiz(const mapa& m, const vector<Agente>& agentes) {

     NodoCBS raiz;
     raiz.coste = 0;
     raiz.caminos.clear();
     raiz.restricciones.resize(agentes.size());
        for (const auto& agente : agentes) {
            vector<int> h = distanciasBFS(m, agente.destino);
            vector<int> camino = aEstrella(m, agente.origen, agente.destino, h, {});
            raiz.caminos.push_back(camino);
            raiz.coste += camino.size()-1;
        }
    
     return raiz;


    }

    bool crearHija(const mapa& m, const vector<Agente>& agentes, const NodoCBS& padre,
               int robot, const restriccion& r, NodoCBS& hija){
                
                // Restriccion tipo vertice {c.celda,c.t}
                hija = padre;
                hija.restricciones[robot].push_back(r);
                vector<int> h = distanciasBFS(m, agentes[robot].destino);
                vector<int> camino = aEstrella(m, agentes[robot].origen, agentes[robot].destino, h, hija.restricciones[robot]);
                if (camino.empty()) return false;  // no hay solución
                hija.caminos[robot] = camino;
                hija.coste = 0;
                for (const auto& c : hija.caminos) {
                    hija.coste += c.size() - 1;
                }

                return true;
               
            
            }

        bool cbs(const mapa& m, const vector<Agente>& agentes, vector<vector<int>>& solucion) {
            NodoCBS raiz = crearRaiz(m, agentes);
           
            vector<NodoCBS> nodos; // para almacenar los nodos generados
            priority_queue<pair<int, int>, vector<pair<int, int>>, greater<>> abiertos;
            nodos.push_back(raiz);
            abiertos.push({raiz.coste, 0}); // almacenar el índice del nodo en el vector 'nodos'
            

            while (!abiertos.empty()) {
                NodoCBS actual = nodos[abiertos.top().second];
                abiertos.pop();



                conflicto c;
                if (!primerconflicto(actual.caminos, c)) {
                    solucion = actual.caminos;
                    return true;  // solución encontrada
                }

                
                restriccion r1 = {c.celda, c.t, c.desde};
                restriccion r2;
                if (c.desde == -1) r2 = {c.celda, c.t};            // vértice: la misma
                else               r2 = {c.desde, c.t, c.celda};   // arista: invertida

                NodoCBS hijo1, hijo2;
                if (crearHija(m, agentes, actual, c.a1, r1, hijo1)) {
                    nodos.push_back(hijo1);
                    abiertos.push({hijo1.coste, (int)(nodos.size() - 1)});
                }
                if (crearHija(m, agentes, actual, c.a2, r2, hijo2)) {
                    nodos.push_back(hijo2);
                    abiertos.push({hijo2.coste, (int)(nodos.size() - 1)});
                }
            }

            return false;  // no hay solución
        }

        





    int main() {
        
    
        string nombreMapa = "mapa_pasillo.txt";
        string nombreAgentes = "agentes_pasillo.txt";
        mapa m;
        vector<Agente> agentes;
        
        if (!leerMapa(nombreMapa, m))
         { cout << "No se pudo leer el mapa" << endl; return 1; }

        
        if (!leeragentes(nombreAgentes, m, agentes))
         { cout << "No se pudo leer los agentes" << endl; return 1; }

        for (int i = 0; i < agentes.size(); i++) {
            cout << "Agente " << i+1 << ": origen = " << agentes[i].origen
                 << ", destino = " << agentes[i].destino << endl;
        }

        for (int i = 0; i < agentes.size(); i++) {
            vector<int> v = vecinos(m, agentes[i].origen);
            cout << "Vecinos del agente " << i+1 << " en la celda " << agentes[i].origen << ": ";
            for (int j = 0; j < v.size(); j++) {
                cout << v[j] << " ";
            }
            cout << endl;
        }


     for (int i = 0; i < m.alto * m.ancho; ++i) {
     if (!m.libre[i]) continue;

     vector<int> distancias = distanciasBFS(m, i);
     cout << "Desde la celda " << i << ": ";

     for (int j = 0; j < m.alto * m.ancho; ++j) {
        cout << j << "=";
        if (!m.libre[j]) {
            cout << "# ";  // pared
        } else if (distancias[j] == -1) {
            cout << "X ";  // libre, pero inalcanzable
        } else {
            cout << distancias[j] << " ";
        }
     }
     cout << endl;

       
    
    }
    vector<int> h = distanciasBFS(m, 2);
    vector<int> camino = aEstrella(m, 5, 2, h,{});
        for (int j = 0; j < camino.size(); ++j) {
            cout << camino[j] << " ";
        }
        cout << endl;
    vector<restriccion> r{{7,2}};
    vector<int> camino2 = aEstrella(m, 5, 9, distanciasBFS(m,9),r);
        for (int j = 0; j < camino2.size(); ++j) {
            cout << camino2[j] << " ";
        }
        cout << endl;

    vector<restriccion> r2 = { {9, 6} };
    vector<int> camino3 = aEstrella(m, 5, 9, distanciasBFS(m, 9), r2);
    for (int j = 0; j < camino3.size(); ++j) cout << camino3[j] << " ";
    cout << endl;
    
    vector<restriccion> r3 = { {8,3,7} };
    vector<int> camino4 = aEstrella(m, 5, 9, distanciasBFS(m, 9), r3);
    for (int j = 0; j < camino4.size(); ++j) cout << camino4[j] << " ";
    cout << endl;

    vector<vector<int>> caminos;     // caminos[i] = camino del robot i (celda en t = 0, 1, 2...)

    for (int i = 0; i < agentes.size(); i++) {
        vector<int> h = distanciasBFS(m, agentes[i].destino);
        caminos.push_back( aEstrella(m, agentes[i].origen, agentes[i].destino, h, {}) );
    }

    conflicto c;
    if (primerconflicto(caminos, c))
        cout << "Conflicto: robots " << c.a1 << " y " << c.a2
            << ", celda " << c.celda << ", t = " << c.t << endl;
    else
        cout << "Sin conflictos" << endl;

   
    vector<vector<int>> prueba = { {6, 7}, {7, 6} };   // se intercambian entre t = 0 y t = 1

    conflicto c2;
    if (primerconflicto(prueba, c2))
        cout << "Prueba arista: robots " << c2.a1 << " y " << c2.a2
         << ", celda " << c2.celda << ", t = " << c2.t
         << ", desde " << c2.desde << endl;
    else
        cout << "Prueba arista: sin conflictos" << endl;

    
    NodoCBS raiz = crearRaiz(m, agentes);
    cout << "Coste raiz: " << raiz.coste << endl;

    NodoCBS hijaA;
    if (crearHija(m, agentes, raiz, 0, {7, 2}, hijaA))
    cout << "Coste hija A: " << hijaA.coste << endl;   // esperado: 9

    NodoCBS hijaB;
    if (crearHija(m, agentes, raiz, 1, {7, 2}, hijaB))
    cout << "Coste hija B: " << hijaB.coste << endl;


    conflicto cA;
    if (primerconflicto(hijaA.caminos, cA))
       // imprime celda, t y desde
        cout << "Conflicto hija A: robots " << cA.a1 << " y " << cA.a2
            << ", celda " << cA.celda << ", t = " << cA.t
            << ", desde " << cA.desde << endl;
    
    conflicto cB;
    if (primerconflicto(hijaB.caminos, cB))
        cout << "Conflicto raiz hija B: robots " << cB.a1 << " y " << cB.a2
            << ", celda " << cB.celda << ", t = " << cB.t
            << ", desde " << cB.desde << endl;


     vector<vector<int>> solucion;
     if (cbs(m, agentes, solucion)) {
    for (int i = 0; i < solucion.size(); i++) {
        cout << "Robot " << i << ": ";
        for (int celda : solucion[i]) cout << celda << " ";
        cout << endl;
    }
    } else {
    cout << "Sin solucion" << endl;
    }

    return 0;



}



        
    