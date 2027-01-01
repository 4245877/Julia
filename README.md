# Julia

Julia — виртуальный 3D-персонаж на C++20 для Windows x64. Основной desktop
запускает кинематическое тело, анимацию, глаза и OpenGL-рендерер. У руки и
свободного тела есть отдельные стенды MuJoCo 3.3.7. Внедрение ИИ отложено.

Основная модель Original поддерживает клипы, взгляд, моргание, кисти и захват.
На Detailed (v9) можно проверять отрисовку, суставы, постановку стоп, Idle и Ready.
[Сравнение моделей и результаты проверки](docs/maintenance_audit.md).
Для [экспериментального скелета Detailed 2А](docs/detailed_2a.md) подготовлены
отдельная сцена в `deliverables/Detailed-2A/` и CPU-проверка `julia_detailed_2a`.
[Stage 7K](docs/body_core_stage7k.md) описывает историческую приёмку физического стенда.

## Сборка и запуск

Из корня проекта в PowerShell. Нужны Visual Studio с C++ Desktop workload,
Windows SDK, CMake 3.25+, Ninja и vcpkg. На новой установке загрузите ресурсы
Git LFS и выполните команды ниже.

```powershell
.\tools\setup-physics.ps1
.\tools\build.ps1
.\julia_desktop\julia_desktop.exe --window --no-save
```

Для демонстрации Idle запустите `.\julia_desktop\julia_desktop.exe --idle --window --no-save`.
Пробел переводит Рафталию в стойку Ready и возвращает в Idle. На Original
клавиша O раскрывает и расслабляет кисти. F10 переключает Full Window и Desktop Avatar.

В этом рабочем дереве зависимости уже установлены. Для локальной сборки
используйте `.\tools\build.ps1 -UseInstalledDependencies`. Запуск EXE без
аргументов читает `julia_desktop/display.ini`. F10 переключает режим окна,
F9 переключает закрепление аватара. Комплект Original переносится целиком.
[Конфигурации Release, команды проверки и управление](docs/desktop.md).

## Выбор персонажа

В [main.cpp](apps/julia_desktop/main.cpp) измените только строку
`constexpr auto ActiveModel = CharacterModel::Original;` на
`constexpr auto ActiveModel = CharacterModel::Detailed;` и пересоберите приложение.
Путь к FBX в командной строке имеет приоритет и работает без пересборки.

```powershell
.\tools\build.ps1 -UseInstalledDependencies -SkipTests
.\julia_desktop\julia_desktop.exe --window --idle --no-save 'F:\Work\Raphtalia Model\Raphtalia_v9.fbx'
```

Внешний FBX нужен только для v9. Путь `DetailedModelPath` указан рядом с переключателем.
Исходники Blender приложение не загружает.

## Где искать

| Путь | Назначение |
| --- | --- |
| `apps/julia_desktop/`, `apps/julia_body_sim/` | Приложение и CPU-стенд кинематического тела |
| `apps/julia_arm_physics/`, `apps/julia_body_physics/`, `libs/physics/` | Стенды и контроллеры MuJoCo |
| `libs/`, `plugins/render_opengl/` | Импорт, анимация, кинематика, сцена и рендерер |
| `assets/`, `tests/` | Авторские ресурсы, тесты и эталоны |
| `cmake/`, `tools/` | Сборка, проверки и обслуживание |

- [Архитектура](docs/architecture.md)
- [Очистка, проверка архивов и история аудитов](docs/maintenance_audit.md)
- [Подготовка ресурсов Raphtalia](tools/raphtalia/README.md)
