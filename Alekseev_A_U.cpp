#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <iomanip>
#include <exception>
#include <cmath>
#include <ctime>
#include <chrono>
#include <algorithm>

#define toRadians(x) ((x) * M_PI / 180.0f)
#define M_PI 3.14159265358979323846
const double EARTH_RADIUS_KM = 6371; // Радиус Земли в км
using namespace std;

struct Coordinate {
    double latitude;
    double longitude;
    double height;
};

// Функция для конвертации баллов ветра в скорость (км/ч)
double windSpeedFromBeaufort(int windScale) {
    double speedInMps; // Скорость ветра в м/с
    switch (windScale) {
    case 0: speedInMps = 0.0; break; // Штиль
    case 1: speedInMps = 1.5; break; // Тихий
    case 2: speedInMps = 3.3; break; // Лёгкий
    case 3: speedInMps = 5.5; break; // Слабый
    case 4: speedInMps = 8.0; break; // Умеренный
    case 5: speedInMps = 10.8; break; // Свежий
    case 6: speedInMps = 13.9; break; // Сильный
    case 7: speedInMps = 17.2; break; // Крепкий
    case 8: speedInMps = 20.8; break; // Крепкий
    case 9: speedInMps = 24.5; break; // Штормовой
    case 10: speedInMps = 28.5; break; // Сильный шторм
    case 11: speedInMps = 32.6; break; // Ураганный
    default: speedInMps = 0.0; // Неизвестная шкала
    }
    return speedInMps * 3.6; // Перевод в км/ч
}
// Функция для преобразования числового ввода направления ветра в градусы
double windDirectionFromInput(int directionInput) {
    switch (directionInput) {
    case 1: return 0.0;   // Север
    case 2: return 90.0;  // Восток
    case 3: return 180.0; // Юг
    case 4: return 270.0; // Запад
    case 5: return 45.0;  // Северо-восток
    case 6: return 315.0; // Северо-запад
    case 7: return 135.0; // Юго-восток
    case 8: return 225.0; // Юго-запад
    default:
        cerr << "Error: Wrong wind direction. The default value (server) is used." << endl;
        return 0.0; // По умолчанию север
    }
}

// Функция для парсинга строки в координаты
Coordinate parseCoordinate(const string& line) {
    istringstream iss(line);
    string latStr, lonStr, heightStr;

    try {
        getline(iss, latStr, ';');
        getline(iss, lonStr, ';');
        getline(iss, heightStr);

        Coordinate coord;
        coord.latitude = stod(latStr);
        coord.longitude = stod(lonStr);
        coord.height = stod(heightStr);

        return coord;
    }
    catch (const exception& e) {
        cerr << "Ошибка при парсинге строки: " << e.what() << endl;
        throw;
    }
}
//Функция для расчета расстояния между точек
double distance(const Coordinate& p1, const Coordinate& p2) {
    double dLat = toRadians(p2.latitude - p1.latitude);
    double dLon = toRadians(p2.longitude - p1.longitude);

    double lat1 = toRadians(p1.latitude);
    double lat2 = toRadians(p2.latitude);

    double a = pow(sin(dLat / 2), 2) +
        cos(lat1) * cos(lat2) *
        pow(sin(dLon / 2), 2);
    double c = 2 * atan2(sqrt(a), sqrt(1 - a));

    double distance = EARTH_RADIUS_KM * c;

    // Корректируем расстояние с учетом высоты
    double heightDiff = (p2.height - p1.height)/1000;
    distance = sqrt(distance * distance + heightDiff * heightDiff);

    return distance;
}
//Функция для расчета азимута
double calculateAzimuth(double lat1, double lon1, double lat2, double lon2) {
    // Переводим координаты в радианы
    lat1 = toRadians(lat1);
    lon1 = toRadians(lon1);
    lat2 = toRadians(lat2);
    lon2 = toRadians(lon2);

    // Разница долгот
    double deltaLon = lon2 - lon1;

    // Вычисление азимута
    double y = sin(deltaLon) * cos(lat2);
    double x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(deltaLon);

    // Перевод азимута в градусы (с добавлением +360 для положительного значения)
    double azimuth = atan2(y, x) * 180.0 / M_PI;
    return fmod(azimuth + 360.0, 360.0); // Нормализация в диапазоне [0, 360)
}
//Функция для расчета веремени палета
double calculateFlightTime(const Coordinate& p1, const Coordinate& p2,double maxSpeed, int windScale, double windDirection) {
    // Рассчитываем расстояние
    double dist = distance(p1, p2);

    // Наклон траектории
    double heightDiff = (p2.height - p1.height) / 1000.0; // Высота в км
    double horizontalDist = sqrt(dist * dist - heightDiff * heightDiff);
    double inclineFactor = 1 + sin(atan2(heightDiff, horizontalDist));

    // Влияние ветра
    double droneDirection = calculateAzimuth(p1.latitude, p1.longitude, p2.latitude, p2.longitude);
    double windSpeed = windSpeedFromBeaufort(windScale); // Скорость ветра в км/ч
    double windEffect = windSpeed * cos(toRadians(windDirection - droneDirection));

    // Итоговая скорость
    double actualSpeed = maxSpeed + windEffect;
    if (actualSpeed < 0) actualSpeed = 0.1; // Минимальная скорость, чтобы не делить на 0

    // Время полёта в часах
    double timeInHours = (dist / actualSpeed) * inclineFactor;

    // Возвращаем время в минутах
    return timeInHours * 60;
}
//Функция Случайная вставка
void Random_starting_City(int random_city, int leng,double** calculations_time) {
    srand(time(NULL));
    cout << endl << "\tRandom starting City" << endl;
    auto start = std::chrono::high_resolution_clock::now();
    int* route = new int [leng+1];
    route[0] = random_city;
    bool* visited = new bool[leng];
    for (int i = 0;i < leng;i++)
        visited[i] = { false };
    visited[route[0]] = true;
   
    for (int i = 1; i < leng; ++i) {
        int randomIndex;
        do {
            randomIndex = rand() % leng;
        } while (visited[randomIndex]);
        route[i] = randomIndex;
        visited[randomIndex] = true;
    }

    route[leng] = route[0];

    double totalDistance = 0;
    cout << "Route Mape: \t";
    for (int i = 0; i <= leng; ++i) {
        cout << route[i] + 1 << " \t ";
        if (i < leng) {
            totalDistance += calculations_time[route[i]][route[i + 1]];
        }
    }
    cout << endl << "Total time: " << totalDistance << endl;

    delete[] route;
    delete[] visited;
    auto stop = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(stop - start);
    cout << "Execution time: " << duration.count() << " microseconds" << endl;

}
// Функция Ближайший сосед
void Nearest_neighbor(int random_city, int leng, double** calculations_time) {
    cout << endl << "\tNearest neighbor" << endl;
    srand(time(NULL));
    auto start = chrono::high_resolution_clock::now();
    int* march= new int[leng+1];
    int  Ci = 0, numci = 0, City = 0;
    double summa = 0, min = 1000000000;
    double* cop= new double[leng];
    double** copa= new double* [leng];
    for (int i = 0; i < leng; i++) {
        copa[i] = new double[leng];
    }
    for (int i = 0; i < leng; i++) {
        for (int j = 0; j < leng; j++) {
            copa[i][j] = calculations_time[i][j];
        }
    }
    for (int c = 0; c < leng + 1; c++)
        march[c] = 0;
    Ci = random_city + 1;
    City = Ci;

    
    for (int i = 0; i < leng; i++)
        copa[i][Ci - 1] = 0;
    for (int c = 0; c < leng; c++)
        cop[c] = copa[City - 1][c];
    for (int c = 0; c < leng - 1; c++) {
        march[c] = Ci;
        for (int i = 0; i < leng; i++) {
            if (copa[march[c] - 1][i] != 0.000000) {
                if (copa[march[c] - 1][i] < min) {
                    min = copa[march[c] - 1][i];
                    numci = i + 1;
                }
            }

        }
        for (int i = 0;i < leng;i++)
            copa[i][numci - 1] = 0;
        summa += min;
        Ci = numci;
        march[c + 1] = Ci;
        min = 1000000;  
    }
   
    march[leng] = City;
    summa += calculations_time[march[leng-1]-1][City-1];
    cout << "Route Map: \t";
    for (int i = 0; i < leng + 1; i++)
        cout << march[i] << "\t";
    cout <<endl<< "Total time:" << summa << endl;
    for (int i = 0; i < leng; i++) {
        delete[] copa[i];
    }
    delete[] copa;
    delete[] march;
    delete[] cop;
    auto stop = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(stop - start);
    cout << "Execution time: " << duration.count() << " microseconds" << endl;

}
//Функция Ближайшая вставка
void The_nearest_insert(int random_city, int leng, double** calculations_time) {
    cout << endl << "\tThe nearest insert" << endl;
    srand(time(NULL));
    auto start = chrono::high_resolution_clock::now();
    bool x = false;
    int  city = 0, city2 = 0, city3 = 0, city4 = 0, citycop = 0, Q = 1;
    double min = 10000, min1 = 10000, min2 = 10000, SUMMA = 0;
    double* cop = new double[leng];
    double** CITI = new double* [leng];
    for (int i = 0; i < leng; i++) {
        CITI[i] = new double[leng];
    }
    for (int i = 0; i < leng; i++) {
        for (int j = 0; j < leng; j++) {
            CITI[i][j] = calculations_time[i][j];
        }
    }
    city = random_city;
    citycop = city;
    for (int c = 0; c < leng; c++)
        cop[c] = CITI[city][c];

    // Создание динамического вектора
    vector<int> march({ city + 1 });

    // Добавление элемента в вектор
    for (int c = 0; c < leng; c++)
        CITI[c][city] = 0;
    for (int i = 0; i < leng - 1; i++) {
        if (i == 0) {
            for (int c = 0; c < leng; c++) {
                if (CITI[city][c] != 0) {
                    if (CITI[city][c] < min) {
                        min = CITI[city][c];
                        city2 = c;
                    }
                }
            }
            for (int c = 0; c < leng; c++)
                CITI[c][city2] = 0;
            auto it = min_element(march.begin(), march.end(), [&](int a, int b) {
                return CITI[a - 1][city2 - 1] < CITI[b - 1][city2 - 1];
                });
            march.insert(it + 1, city2 + 1);
            for (int i = 0; i < march.size() - 1; i++) {
                SUMMA += calculations_time[int(march[i] - 1)][int(march[i + 1] - 1)];

            }
            min = 1000000;
        }
        else {
            for (int c = 0; c < leng; c++) {
                if (CITI[city][c] != 0) {
                    if (CITI[city][c] < min) {
                        min = CITI[city][c];
                        city3 = c;
                    }
                }
                if (CITI[city2][c] != 0) {
                    if (CITI[city2][c] < min2) {
                        min2 = CITI[city2][c];
                        city4 = c;
                    }
                }
            }
            if (min < min2) {
                city2 = city3;
            }
            else {
                city = city2;
                city2 = city4;
                Q++;
            }
            min = 1000000000;
            min2 = 10000000;
            for (int c = 0; c < leng; c++)
                CITI[c][city2] = 0;
            auto it = min_element(march.begin(), march.end(), [&](int a, int b) {
                return CITI[a - 1][city2] < CITI[b - 1][city2];
                });
            march.insert(it + Q, city2 + 1);
            SUMMA = 0;
            for (int i = 0; i < march.size() - 1; i++) {
                SUMMA += calculations_time[int(march[i] - 1)][int(march[i + 1] - 1)];
            }
        }
    }
    march.push_back(citycop + 1);
    SUMMA += calculations_time[city2][citycop];
    cout << "Route Map: \t";
    for (int i = 0; i < leng + 1; i++)
        cout << march[i] << "\t";
    cout << endl << "Total time:" << SUMMA;
    auto stop = chrono::high_resolution_clock::now();
    auto duration = chrono::duration_cast<chrono::microseconds>(stop - start);
    cout <<endl<< "Execution time: " << duration.count() << " microseconds" << endl;
}
//Функция Дальня вставка
void The_farthest_insert(int random_city, int leng, double** calculations_time) {
    cout << endl << "\tThe farthest insert" << endl;
    srand(time(NULL));
    auto start = chrono::high_resolution_clock::now();
    int* march = new int[leng + 1];
    int  Ci = 0, numci = 0, City = 0;
    double summa = 0, max = 0;
    double* cop = new double[leng];
    double** copa = new double* [leng];
    for (int i = 0; i < leng; i++) {
        copa[i] = new double[leng];
    }
    for (int i = 0; i < leng; i++) {
        for (int j = 0; j < leng; j++) {
            copa[i][j] = calculations_time[i][j];
        }
    }
    for (int c = 0; c < leng + 1; c++)
        march[c] = 0;
    Ci = random_city + 1;
    City = Ci;


    for (int i = 0; i < leng; i++)
        copa[i][Ci - 1] = 0;
    for (int c = 0; c < leng; c++)
        cop[c] = copa[City - 1][c];
    for (int c = 0; c < leng - 1; c++) {
        march[c] = Ci;
        for (int i = 0; i < leng; i++) {
            if (copa[march[c] - 1][i] != 0.000000) {
                if (copa[march[c] - 1][i] > max) {
                    max = copa[march[c] - 1][i];
                    numci = i + 1;
                }
            }

        }
        for (int i = 0;i < leng;i++)
            copa[i][numci - 1] = 0;
        summa += max;
        Ci = numci;
        march[c + 1] = Ci;
        max = 0;
    }

    march[leng] = City;
    summa += calculations_time[march[leng - 1] - 1][City - 1];
    cout << "Route Map: \t";
    for (int i = 0; i < leng + 1; i++)
        cout << march[i] << "\t";
    cout << endl << "Total time:" << summa << endl;
    for (int i = 0; i < leng; i++) {
        delete[] copa[i];
    }
    delete[] copa;
    delete[] march;
    delete[] cop;
    auto stop = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(stop - start);
    cout << "Execution time: " << duration.count() << " microseconds" << endl;

}

int main() {
    ifstream file("touch.csv");
    if (!file.is_open()) {
        cout << "The file was not found";
        return 0;
    }
    int windScale;
    int windDirectionInput;
    srand(time(NULL));
    cout << "Enter the wind scores (0-11): ";
    cin >> windScale;
    if (windScale < 0 || windScale > 11) {
        cerr << "Error: Incorrect wind scores. The default value (0) is used." << endl;
        windScale = 0;
    }

    cout << "Enter the wind direction (1-North, 2-East, 3-South, 4-West,"
        << "5-Northeast, 6-Northwest, 7-Southeast, 8-Southwest): ";
    cin >> windDirectionInput;
    double windDirection = windDirectionFromInput(windDirectionInput);

    double maxSpeed = 0; // Максимальная скорость дрона в км/ч
    cout << "Enter the wind max Speed DRONE: ";
    cin >> maxSpeed;
    bool loge = false;
    cout << "Output logs (1-yes, 0-no):";
    cin >> loge;
    vector<Coordinate> coordinates;

    string line;
    bool skipHeader = true;

    while (getline(file, line)) {
        if (skipHeader) {
            skipHeader = false;
            continue;
        }

        try {
            Coordinate coord = parseCoordinate(line);
            coordinates.push_back(coord);
        }
        catch (...) {
            cerr << "A line was skipped: " << line << endl;
        }
    }
    int length = coordinates.size();
    int random_city = rand() % length;
    cout << "Random starting City: " << random_city+1 << endl;
    double** calculations_distance = new double* [length];
    double** calculations_time = new double* [length];
    
    for (int i = 0; i < length; i++) {
        calculations_distance[i] = new double[length];
        calculations_time[i] = new double[length];
    }
    
    cout << fixed << setprecision(6); 

    for (size_t i = 0; i < length; ++i) {
        const auto& coord = coordinates[i];
        if (loge) {
            cout << "coordinate #" << i + 1 << ": latitude: " << coord.latitude
            << ", longitude: " << coord.longitude
            << ", height: " << coord.height << endl;
        }
    }
    file.close();
    for (int i = 0; i < length; ++i) {
        for (int j = 0; j < length; ++j) {
            double dist = distance(coordinates[i], coordinates[j]);
            calculations_distance[i][j] = dist;
            if (loge) {
                cout << "The distance between the point " << i + 1 << " and point " << j + 1 << ": "
                    << dist << " km" << endl;
            }
        }
    }


    for (int i = 0; i < length; ++i) {
        for (int j = 0; j < length; ++j) {
            double flightTimeMinutes = calculateFlightTime(coordinates[i], coordinates[j],
                maxSpeed, windScale, windDirection);
            calculations_time[i][j] = flightTimeMinutes;
            if (loge) {
                cout << "Flight time between points " << i + 1 << " и " << j + 1 << ": "
                    << flightTimeMinutes << " minutes" << endl;
            }
        }
    }
    if (loge) {
        cout << "distance matrix" << endl;
        for (int i = 0; i < length; ++i) {
            for (int j = 0; j < length; ++j) {
                cout << calculations_distance[i][j] << "\t";
            }
            cout << endl;
        }
    }
    cout << "======================================================================================"<<endl;
    cout << "time matrix" << endl;
    for (int i = 0; i < length; ++i) {
        for (int j = 0; j < length; ++j) {
            cout << calculations_time[i][j] << "\t";
        }
        cout << endl;
    }
    cout << "======================================================================================" << endl;
    Random_starting_City(random_city,length, calculations_time);
    cout << "======================================================================================" << endl;
    Nearest_neighbor(random_city,length, calculations_time);
    cout << "======================================================================================" << endl;
    The_nearest_insert(random_city, length, calculations_time);
    cout << "======================================================================================" << endl;
    The_farthest_insert(random_city, length, calculations_time);
    for (int i = 0; i < length; i++) {
        delete[] calculations_distance[i];
        delete[] calculations_time[i];
    }
    delete[] calculations_distance;
    delete[] calculations_time;
    return 0;
}
