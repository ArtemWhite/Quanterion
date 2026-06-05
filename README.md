# Лабораторная работа №1 (C++). Кватернион

[![CI/CD](../../actions/workflows/classroom.yml/badge.svg?branch=main&event=workflow_dispatch)](../../actions/workflows/classroom.yml)

Библиотека для работы с **кватернионами** на C++ (стандарт C++17). Реализует класс `Quat` с полным набором алгебраических операций, вращением векторов в 3D и конвертацией в матрицы поворота. Тестирование — на базе **GoogleTest**.

## Возможности

### Конструкторы

| Конструктор | Описание |
|---|---|
| `Quat(a, b, c, d)` | Из компонентов (w=a, x=b, y=c, z=d) |
| `Quat()` | Нулевой кватернион `(0, 0, 0, 0)` |
| `Quat(angle, is_radians, axis)` | Из угла и оси вращения (градусы или радианы) |
| `Quat(Matrix3x3)` | Из матрицы поворота 3×3 |

### Операции

| Оператор / Метод | Описание |
|---|---|
| `+`, `+=` | Сложение кватернионов |
| `-`, `-=` | Вычитание кватернионов |
| `*`, `*=` | Умножение кватернионов (композиция поворотов) |
| `scalar * q` | Умножение на скаляр |
| `q * vector3_t` | Вращение 3D-вектора кватернионом |
| `==`, `!=` | Покомпонентное сравнение |
| `~q` | Сопряжение |
| `(float)q` | Норма (модуль) кватерниона |

### Методы

| Метод | Описание |
|---|---|
| `norm()` | Вычисление нормы кватерниона |
| `normalized()` | Возвращает нормированный кватернион (единичная норма) |
| `conjugate()` | Сопряжённый кватернион |
| `inverse()` | Обратный кватернион |
| `rotation_matrix()` | Матрица поворота 3×3 |
| `matrix()` | Матрица поворота 4×4 (однородные координаты) |
| `data()` | Указатель на компоненты (b, c, d, a) |

## Структура проекта

```
.
├── include/
│   └── quat.h          # Класс Quat и вспомогательные типы (vector3_t, Matrix3x3, Matrix4x4)
├── src/
│   ├── main.cpp         # Точка входа (пустая — библиотечный проект)
│   └── quat.cpp         # Реализация всех методов Quat
├── test/
│   └── tests.cpp        # 28 unit-тестов на базе GoogleTest
├── googletest/           # GoogleTest (подмодуль)
└── .github/workflows/   # CI/CD пайплайн
```

## Алгоритмические детали

### Хранение компонентов

Компоненты хранятся в порядке `{ b, c, d, a }` (т.е. `x, y, z, w`). Это соответствует соглашениям многих графических библиотек.

### Умножение кватернионов

Реализована формула Гамильтона:

```
q1 * q2 = (w1*w2 - x1*x2 - y1*y2 - z1*z2) +
          (w1*x2 + x1*w2 + y1*z2 - z1*y2) * i +
          (w1*y2 - x1*z2 + y1*w2 + z1*x2) * j +
          (w1*z2 + x1*y2 - y1*x2 + z1*w2) * k
```

### Вращение вектора

```
v' = q * v_quat * conjugate(q)
```

### Конвертация в матрицу 3×3

Классическая формула для матрицы поворота из единичного кватерниона:

```
[ 1-2y²-2z²    2xy-2zw     2xz+2yw  ]
[ 2xy+2zw      1-2x²-2z²   2yz-2xw  ]
[ 2xz-2yw      2yz+2xw     1-2x²-2y²]
```

### Из матрицы в кватернион

Алгоритм на основе следа матрицы (`trace = m00 + m11 + m22`):
- Если `trace > 0` — прямой метод
- Иначе — выбирается наибольший диагональный элемент и вычисляется через соответствующую формулу
- Результат нормируется

## Сборка и запуск

### Зависимости

- Компилятор C++17 (GCC, Clang, MSVC)
- **GoogleTest** (включён как подмодуль в `googletest/`)
- CMake ≥ 3.29

### Сборка проекта

```bash
mkdir build && cd build
cmake .. -DCMAKE_TOOLCHAIN_FILE=../vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build .
```

### Сборка и запуск тестов

```bash
cd build
cmake .. -DBUILD_TESTS=ON
cmake --build .
ctest
```

## Тесты (GoogleTest)

28 unit-тестов, покрывающих:

| Категория | Тесты |
|---|---|
| **Конструкторы** | Default, FromComponents |
| **Вращение** | IdentityRotation, AxisAlignment, Rotation180Degrees, Rotation360Degrees, CombinedRotations |
| **Операции** | Addition, Subtraction (через scalar), ScalarMultiplication, Conjugate, MultiplicationOrder, ChainedOperations, Division (через inverse) |
| **Свойства** | Norm, IdentityMultiplication, ConjugateInversion |
| **Матрицы** | RotationMatrixIdentity, MatrixMultiplication, ConversionConsistency, FromToMatrixConsistency, IdentityRotationMatrix |
| **Векторы** | DoubleRotation |
| **Граничные случаи** | ZeroQuaternion, Normalization, ZeroAxis, ZeroAngle, InverseIdentity |
| **Единицы измерения** | RadiansVsDegrees |
| **Сравнение** | NearEquality |

## CI/CD

Пайплайн включает проверку форматирования (`clang-format`) и сборку с тестированием.

### Матрица тестирования

- **ОС:** Linux (Ubuntu 22.04), Windows Server 2019, macOS 14
- **Компиляторы:** GCC 11, Clang 18, MSVC 2019, AppleClang 18
- **Конфигурации:** Release, Debug, AddressSanitized, LeakSanitized, UndefinedBehaviorSanitized, ThreadSanitized, MemorySanitized
