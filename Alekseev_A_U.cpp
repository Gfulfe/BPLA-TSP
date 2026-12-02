#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace std;

constexpr double PI = 3.14159265358979323846;
constexpr double EARTH_RADIUS_KM = 6371.0;
constexpr double INF = numeric_limits<double>::infinity();

struct Coordinate {
    double latitude{};
    double longitude{};
    double height{}; // metres
};

using Matrix = vector<vector<double>>;

double toRadians(double degrees) {
    return degrees * PI / 180.0;
}

double windSpeedFromBeaufort(int scale) {
    static const double speedsMps[] = {
        0.0, 1.5, 3.3, 5.5, 8.0, 10.8,
        13.9, 17.2, 20.8, 24.5, 28.5, 32.6
    };
    if (scale < 0 || scale > 11) {
        throw invalid_argument("Шкала Бофорта должна быть в диапазоне 0-11.");
    }
    return speedsMps[scale] * 3.6; // km/h
}

double windDirectionFromInput(int input) {
    switch (input) {
    case 1: return 0.0;   // север
    case 2: return 90.0;  // восток
    case 3: return 180.0; // юг
    case 4: return 270.0; // запад
    case 5: return 45.0;  // северо-восток
    case 6: return 315.0; // северо-запад
    case 7: return 135.0; // юго-восток
    case 8: return 225.0; // юго-запад
    default:
        throw invalid_argument("Направление ветра должно быть в диапазоне 1-8.");
    }
}

string trim(const string& value) {
    const size_t first = value.find_first_not_of(" \\t\\r\\n");
    if (first == string::npos) return "";
    const size_t last = value.find_last_not_of(" \\t\\r\\n");
    return value.substr(first, last - first + 1);
}

Coordinate parseCoordinate(const string& line) {
    istringstream stream(line);
    string latitudeText, longitudeText, heightText, extra;

    if (!getline(stream, latitudeText, ';') ||
        !getline(stream, longitudeText, ';') ||
        !getline(stream, heightText) ||
        getline(stream, extra, ';')) {
        throw invalid_argument("Ожидается три поля, разделённые точкой с запятой.");
    }

    latitudeText = trim(latitudeText);
    longitudeText = trim(longitudeText);
    heightText = trim(heightText);

    size_t pos1 = 0, pos2 = 0, pos3 = 0;
    Coordinate point{
        stod(latitudeText, &pos1),
        stod(longitudeText, &pos2),
        stod(heightText, &pos3)
    };

    if (pos1 != latitudeText.size() ||
        pos2 != longitudeText.size() ||
        pos3 != heightText.size()) {
        throw invalid_argument("В строке координат обнаружены лишние символы.");
    }
    if (!isfinite(point.latitude) || !isfinite(point.longitude) ||
        !isfinite(point.height) ||
        point.latitude < -90.0 || point.latitude > 90.0 ||
        point.longitude < -180.0 || point.longitude > 180.0) {
        throw invalid_argument("Координаты или высота находятся вне допустимого диапазона.");
    }
    return point;
}

double distance(const Coordinate& a, const Coordinate& b) {
    const double lat1 = toRadians(a.latitude);
    const double lat2 = toRadians(b.latitude);
    const double dLat = lat2 - lat1;
    const double dLon = toRadians(b.longitude - a.longitude);

    const double sinLat = sin(dLat / 2.0);
    const double sinLon = sin(dLon / 2.0);
    double haversine = sinLat * sinLat +
        cos(lat1) * cos(lat2) * sinLon * sinLon;
    haversine = clamp(haversine, 0.0, 1.0);

    const double surfaceDistance =
        2.0 * EARTH_RADIUS_KM * atan2(sqrt(haversine), sqrt(1.0 - haversine));
    const double heightDifference = (b.height - a.height) / 1000.0;
    return hypot(surfaceDistance, heightDifference);
}

double calculateAzimuth(const Coordinate& a, const Coordinate& b) {
    const double lat1 = toRadians(a.latitude);
    const double lat2 = toRadians(b.latitude);
    const double deltaLon = toRadians(b.longitude - a.longitude);

    const double y = sin(deltaLon) * cos(lat2);
    const double x = cos(lat1) * sin(lat2) -
        sin(lat1) * cos(lat2) * cos(deltaLon);
    double azimuth = atan2(y, x) * 180.0 / PI;
    return fmod(azimuth + 360.0, 360.0);
}

// windDirectionFrom — метеорологическое направление: ОТКУДА дует ветер
// (например, северный ветер приходит с азимута 0 градусов).
// Для проекции на маршрут переводим его в направление, КУДА дует ветер.
// maxSpeed — воздушная скорость БПЛА; учитывается только продольная
// составляющая ветра. Боковой ветер и ограничения по тяге не моделируются.
double calculateFlightTime(
    const Coordinate& from,
    const Coordinate& to,
    double maxSpeed,
    double windSpeed,
    double windDirectionFrom
) {
    const double routeDistance = distance(from, to);
    if (routeDistance <= 1e-12) {
        return 0.0;
    }

    const double heightDifference = (to.height - from.height) / 1000.0;
    const double horizontalDistance = sqrt(max(
        0.0, routeDistance * routeDistance - heightDifference * heightDifference
    ));
    const double inclineFactor =
        1.0 + sin(atan2(heightDifference, horizontalDistance));

    const double droneDirection = calculateAzimuth(from, to);
    const double windDirectionTo = fmod(windDirectionFrom + 180.0, 360.0);
    const double windEffect = windSpeed *
        cos(toRadians(windDirectionTo - droneDirection));
    const double groundSpeed = maxSpeed + windEffect;

    // Нулевую/отрицательную путевую скорость нельзя подменять фиктивной.
    if (groundSpeed <= 1e-9) {
        return INF;
    }
    return (routeDistance / groundSpeed) * inclineFactor * 60.0;
}

double routeTime(const vector<int>& route, const Matrix& times) {
    double total = 0.0;
    for (size_t i = 0; i + 1 < route.size(); ++i) {
        const double leg = times[route[i]][route[i + 1]];
        if (!isfinite(leg)) {
            return INF;
        }
        total += leg;
    }
    return total;
}

void printResult(
    const string& title,
    const vector<int>& route,
    const Matrix& times,
    chrono::steady_clock::time_point started
) {
    cout << "\n\t" << title << "\nRoute: ";
    for (size_t i = 0; i < route.size(); ++i) {
        cout << route[i] + 1;
        if (i + 1 < route.size()) cout << " -> ";
    }

    const double total = routeTime(route, times);
    cout << "\nTotal time: ";
    if (isfinite(total)) cout << total << " min";
    else cout << "маршрут содержит недостижимый участок";

    const auto elapsed = chrono::duration_cast<chrono::microseconds>(
        chrono::steady_clock::now() - started
    );
    cout << "\nExecution time: " << elapsed.count() << " microseconds\n";
}

vector<int> randomRoute(int start, int count, mt19937& generator) {
    vector<int> route(count);
    for (int i = 0; i < count; ++i) route[i] = i;
    swap(route[0], route[start]);
    shuffle(route.begin() + 1, route.end(), generator);
    route.push_back(start);
    return route;
}

vector<int> nearestNeighbor(int start, const Matrix& times) {
    const int count = static_cast<int>(times.size());
    vector<bool> visited(count, false);
    vector<int> route;
    route.reserve(count + 1);
    route.push_back(start);
    visited[start] = true;

    while (static_cast<int>(route.size()) < count) {
        const int current = route.back();
        int next = -1;
        double best = INF;

        for (int candidate = 0; candidate < count; ++candidate) {
            if (!visited[candidate] && times[current][candidate] < best) {
                best = times[current][candidate];
                next = candidate;
            }
        }

        // Если из текущей вершины нет достижимых рёбер, всё равно
        // добавляем оставшуюся вершину; итог будет помечен как недостижимый.
        if (next == -1) {
            for (int candidate = 0; candidate < count; ++candidate) {
                if (!visited[candidate]) {
                    next = candidate;
                    break;
                }
            }
        }
        route.push_back(next);
        visited[next] = true;
    }

    route.push_back(start);
    return route;
}

// Directed insertion heuristic. For choosing the next vertex, distance
// to the current cycle is symmetrized as min(T[i][k], T[k][i]).
// The actual insertion cost always uses directed edges:
// delta = T[i][k] + T[k][j] - T[i][j].
vector<int> insertionHeuristic(int start, const Matrix& times, bool farthest) {
    const int count = static_cast<int>(times.size());
    if (count == 1) return { start, start };

    vector<bool> inRoute(count, false);
    vector<int> cycle{ start };
    inRoute[start] = true;

    int second = -1;
    double initialBest = farthest ? -1.0 : INF;
    for (int candidate = 0; candidate < count; ++candidate) {
        if (inRoute[candidate]) continue;
        const double candidateDistance = min(
            times[start][candidate], times[candidate][start]
        );
        if ((farthest && candidateDistance > initialBest) ||
            (!farthest && candidateDistance < initialBest)) {
            initialBest = candidateDistance;
            second = candidate;
        }
    }
    if (second == -1) {
        for (int candidate = 0; candidate < count; ++candidate) {
            if (!inRoute[candidate]) { second = candidate; break; }
        }
    }
    cycle.push_back(second);
    inRoute[second] = true;

    while (static_cast<int>(cycle.size()) < count) {
        int selected = -1;
        double selectedDistance = farthest ? -1.0 : INF;

        for (int candidate = 0; candidate < count; ++candidate) {
            if (inRoute[candidate]) continue;
            double distanceToCycle = INF;
            for (int vertex : cycle) {
                distanceToCycle = min(distanceToCycle, min(
                    times[vertex][candidate], times[candidate][vertex]
                ));
            }

            if ((farthest && distanceToCycle > selectedDistance) ||
                (!farthest && distanceToCycle < selectedDistance)) {
                selectedDistance = distanceToCycle;
                selected = candidate;
            }
        }

        if (selected == -1) break;

        size_t bestPosition = 0;
        double bestDelta = INF;
        for (size_t i = 0; i < cycle.size(); ++i) {
            const int from = cycle[i];
            const int to = cycle[(i + 1) % cycle.size()];
            const double oldEdge = times[from][to];
            const double newOut = times[from][selected];
            const double newIn = times[selected][to];

            double delta = INF;
            if (isfinite(oldEdge) && isfinite(newOut) && isfinite(newIn)) {
                delta = newOut + newIn - oldEdge;
            }
            if (delta < bestDelta) {
                bestDelta = delta;
                bestPosition = i + 1;
            }
        }

        cycle.insert(cycle.begin() + static_cast<ptrdiff_t>(bestPosition), selected);
        inRoute[selected] = true;
    }

    cycle.push_back(start);
    return cycle;
}

int main() {
    try {
        ifstream file("touch.csv");
        if (!file.is_open()) {
            cerr << "Не удалось открыть touch.csv. Поместите файл рядом с программой.\n";
            return 1;
        }

        vector<Coordinate> coordinates;
        string line;
        bool skipHeader = true;
        int lineNumber = 0;

        while (getline(file, line)) {
            ++lineNumber;
            if (skipHeader) {
                skipHeader = false;
                continue;
            }
            if (line.empty() || line == "\r") continue;

            try {
                coordinates.push_back(parseCoordinate(line));
            }
            catch (const exception& error) {
                cerr << "Строка " << lineNumber << " пропущена: "
                     << error.what() << '\n';
            }
        }

        const int count = static_cast<int>(coordinates.size());
        if (count < 2) {
            cerr << "Для построения маршрута необходимо минимум две корректные точки.\n";
            return 1;
        }

        int windScale, windDirectionInput;
        double maxSpeed;
        int showLogs;

        cout << "Введите силу ветра по Бофорту (0-11): ";
        if (!(cin >> windScale) || windScale < 0 || windScale > 11) {
            cerr << "Некорректная шкала ветра.\n";
            return 1;
        }

        cout << "Откуда дует ветер? (1-с севера, 2-с востока, 3-с юга, 4-с запада, "
             << "5-с СВ, 6-с СЗ, 7-с ЮВ, 8-с ЮЗ): ";
        if (!(cin >> windDirectionInput) ||
            windDirectionInput < 1 || windDirectionInput > 8) {
            cerr << "Некорректное направление ветра.\n";
            return 1;
        }

        cout << "Введите воздушную скорость БПЛА (км/ч): ";
        if (!(cin >> maxSpeed) || !isfinite(maxSpeed) || maxSpeed <= 0.0) {
            cerr << "Скорость БПЛА должна быть положительным числом.\n";
            return 1;
        }

        cout << "Выводить подробные логи? (1-да, 0-нет): ";
        if (!(cin >> showLogs) || (showLogs != 0 && showLogs != 1)) {
            cerr << "Введите 1 или 0.\n";
            return 1;
        }

        const double windSpeed = windSpeedFromBeaufort(windScale);
        const double windDirectionFrom = windDirectionFromInput(windDirectionInput);

        Matrix distances(count, vector<double>(count, 0.0));
        Matrix times(count, vector<double>(count, 0.0));

        cout << fixed << setprecision(6);
        for (int i = 0; i < count; ++i) {
            if (showLogs) {
                cout << "Точка #" << i + 1 << ": широта=" << coordinates[i].latitude
                     << ", долгота=" << coordinates[i].longitude
                     << ", высота=" << coordinates[i].height << " м\n";
            }

            for (int j = 0; j < count; ++j) {
                distances[i][j] = distance(coordinates[i], coordinates[j]);
                times[i][j] = calculateFlightTime(
                    coordinates[i], coordinates[j], maxSpeed,
                    windSpeed, windDirectionFrom
                );

                if (showLogs) {
                    cout << "Участок " << i + 1 << " -> " << j + 1
                         << ": " << distances[i][j] << " km, ";
                    if (isfinite(times[i][j])) cout << times[i][j] << " min\n";
                    else cout << "недостижим при заданном ветре\n";
                }
            }
        }

        if (showLogs) {
            cout << "\nМатрица времени (минуты):\n";
            for (const auto& row : times) {
                for (double value : row) {
                    if (isfinite(value)) cout << value << '\t';
                    else cout << "INF\t";
                }
                cout << '\n';
            }
        }

        random_device randomDevice;
        mt19937 generator(randomDevice());
        uniform_int_distribution<int> startDistribution(0, count - 1);
        const int start = startDistribution(generator);
        cout << "\nНачальная точка для всех алгоритмов: " << start + 1 << '\n';

        auto started = chrono::steady_clock::now();
        auto route = randomRoute(start, count, generator);
        printResult("Random route", route, times, started);

        started = chrono::steady_clock::now();
        route = nearestNeighbor(start, times);
        printResult("Nearest neighbor", route, times, started);

        started = chrono::steady_clock::now();
        route = insertionHeuristic(start, times, false);
        printResult("Nearest insertion", route, times, started);

        started = chrono::steady_clock::now();
        route = insertionHeuristic(start, times, true);
        printResult("Farthest insertion", route, times, started);
    }
    catch (const exception& error) {
        cerr << "Критическая ошибка: " << error.what() << '\n';
        return 1;
    }

    return 0;
}
