# Запуск и разработка Julia

## Запуск и настройки

```powershell
.\julia_desktop\julia_desktop.exe
.\julia_desktop\julia_desktop.exe --desktop
.\julia_desktop\julia_desktop.exe --window
```

При отсутствии настроек используется Desktop Avatar. Приложение ищет
`assets/` рядом с EXE. Сборка для разработки при отсутствии каталога
использует исходные ресурсы. Модель по умолчанию `Raphtalia_prepared.fbx`
загружается с открытыми кистями и обеими манжетами. В ней 27 мешей,
429 костей и 15 клипов. Можно передать путь к другой модели позиционным
аргументом. Относительный путь отсчитывается от текущего каталога.

`ActiveModel` в [main.cpp](../apps/julia_desktop/main.cpp) задаёт выбор при обычном
запуске без пути. Варианты — `CharacterModel::Original` (по умолчанию),
`CharacterModel::Detailed` (v9) и [`CharacterModel::Detailed4A`](detailed_5a.md).
После замены значения выполните `.\tools\build.ps1 -UseInstalledDependencies -SkipTests`.
Выбор сохраняется в EXE. `display.ini` хранит только параметры отображения.

```powershell
.\julia_desktop\julia_desktop.exe --window --idle --no-save assets/models/Raphtalia_prepared.fbx
.\julia_desktop\julia_desktop.exe --desktop --idle --no-save 'F:\Work\Raphtalia Model\Raphtalia_v9.fbx'
.\julia_desktop\julia_desktop.exe --verify-detailed
```

Обычный запуск показывает исходную позу. Для дыхания и переходов нужен `--idle`.
У всех трёх моделей работают F10, камера, прямое управление суставами, IK запястий,
пауза, опоры и переходы по пробелу. В v9 нет клипов, управления пальцами,
процедурных глаз и захвата. Для неё начальный вид и B ориентированы по лицу.
Клавиши клипов, глаз и O относятся к Original. Две сцены Ready работают
также с Detailed 4А. При обычном запуске для неё нужен внешний
`deliverables\Detailed-4A\Detailed_4A.fbx` в дереве проекта.

Сборка не переносит внешний FBX на другой компьютер. При отсутствии файла
обычный запуск Detailed сообщает об ошибке. Позиционный аргумент по-прежнему
позволяет загрузить другую модель. `--verify-detailed` проверяет экспорт v9,
текстуры, Idle → Ready → Idle и оба режима окна. CTest отмечает проверку как
пропущенную (код 77), если файла нет. Остальные встроенные проверки по умолчанию
используют Original при любом `ActiveModel`. Для `--verify-ready-sphere` и
`--verify-ready-cube` можно указать путь к FBX после частоты, например `mixed`.

У [Detailed 2А](detailed_2a.md) другой скелет. Переключатель Detailed и
`--verify-detailed` по-прежнему относятся к v9. Путь к FBX 2А или 3Б
не подключает калибровку 4А. Для проверки управления 2А
используйте [отдельный CPU-стенд](../tools/raphtalia/README.md#detailed-2а).

`display.ini` рядом с EXE хранит режим, закрепление, размер аватара,
монитор и геометрию Full Window. `--settings path` выбирает другой файл,
`--no-save` запрещает запись. Сохраняйте этот файл при обновлении приложения.
Дополнительные параметры: `--avatar-height 180..720`, `--topmost`,
`--no-topmost`, `--no-eyes`; `--help` выводит справку.

Аватар расположен у нижнего края рабочей области Windows без нижнего отступа;
правый отступ задаёт `avatar_margin_right_dip` (по умолчанию 12 DIP).
DPI и панель задач учитываются автоматически. Для выбора монитора переместите
туда Full Window и нажмите F10. ПКМ по аватару открывает меню режима,
закрепления, размера и выхода. Клавиши работают при фокусе окна.

## Управление

| Действие | Клавиши / мышь |
| --- | --- |
| Desktop Avatar / Full Window | F10 |
| Закрепление аватара поверх окон | F9 |
| Меню аватара | ПКМ по силуэту |
| Вращение камеры в Full Window | Перетаскивание ПКМ |
| Панорамирование | Средняя кнопка или Shift + ПКМ |
| Зум | Колёсико, W / S |
| Смещение кадра | A / D, Q / E или стрелки |
| Фокус на лице / общий фронтальный вид | F / B |
| Предыдущий / следующий клип | PgUp / PgDn |
| Play / pause | Space |
| Stop, exact bind и отключение eye overlay | X или R |
| Loop | L |
| Шаг с паузой на 1/30 с | `,` / `.` |
| Клип blink: natural / independent / gaze / head | 1 / 2 / 3 / 4 |
| Список клипов в консоли | F1 |
| Автономный idle глаз | G |
| Автоматические blink / gaze | H / J |
| Blink обоими / левым / правым глазом | K / U / I |
| Направление взгляда / нейтраль | Numpad 1–9 / Home |
| Камера как цель взгляда | T |
| Средний интервал blink | `[` / `]` |
| Фиксированный seed поведения глаз | F8 |
| Direct mode / полный reset тела | F2 / F6 |
| Предыдущий / следующий сустав, координата, ±5° | Shift+F3 / F3, F4, `-` / `+` |
| Reach/retarget выбранной руки в direct mode | F7 или Shift+F7 для другой руки |
| Кинематические сцены коллизий / обход | F11 / F12 |
| Пауза всей симуляции тела | Pause |
| Раскрыть / расслабить обе кисти в Idle | O |
| Выход | Esc |

ЛКМ зарезервирована для взаимодействия и не двигает камеру.
В Desktop Avatar камера автоматическая; ракурс Full Window сохраняется при F10.

## Idle Рафталии

```powershell
.\julia_desktop\julia_desktop.exe --idle --window --no-save
.\julia_desktop\julia_desktop.exe --idle --desktop --no-save
```

В Idle Рафталия дышит и меняет положение таза и плеч. На Original взгляд
следит за камерой, кисти находятся в расслабленной позе. O за 1 с раскрывает обе
кисти, повторное нажатие так же плавно возвращает их в покой; пока кисти
движутся, нажатие игнорируется. Пробел переключает цель между Idle и Ready.
Переход занимает 1,2 с, повторное нажатие меняет направление из текущего
движения. Pause останавливает тики,
F5 показывает опоры в Full Window, F6 сбрасывает тело и завершает режим Idle.
Взгляд следует за перспективной камерой в Full Window и направлен вдоль
линии обзора в ортографическом Desktop Avatar.

Тот же расчёт доступен без окна. В CSV записываются фаза, координаты суставов,
взгляд, моргание и погрешности обеих опор.

```powershell
.\build\vs-release\apps\julia_body_sim\julia_body_sim.exe --idle --ticks 1200 --idle-ready-at 275 --idle-resume-at 510 --output build/idle-run.csv
.\build\vs-release\apps\julia_body_sim\julia_body_sim.exe --model 'F:\Work\Raphtalia Model\Raphtalia_v9.fbx' --idle --ticks 1200 --idle-ready-at 275 --idle-resume-at 510 --output build/idle-v9.csv
```

`julia_body_sim` по умолчанию использует Original независимо от desktop.
Калибровка выбирается по загруженному ригу.

## Захват сферы на Original и Detailed 4А

`--ready-sphere-demo` запускает три цикла захвата, переноса и отпускания сферы
диаметром 44 мм левой рукой. Кисть подходит ладонью. Сфера прикрепляется в
фактической позе, когда подушечки пальцев и большого пальца образуют опору.
Привязка снимается при потере опоры во время раскрытия. После проверенного
отхода цикл возвращается в Idle.
Камера свободна, взгляд сценария направлен вперёд для воспроизводимости.
В заголовке видны фаза, число завершённых циклов и состояние сферы.
Pause приостанавливает симуляцию, Ctrl+Delete отменяет текущее движение руки.
Когда рука остановилась, Enter возвращает сцену в Idle и повторяет прерванный
цикл. Если сфера была прикреплена, сначала выполняется проверенное отпускание.

```powershell
.\julia_desktop\julia_desktop.exe --window --no-save --ready-sphere-demo
.\julia_desktop\julia_desktop.exe --desktop --no-save --ready-sphere-demo
.\build\vs-release\apps\julia_body_sim\julia_body_sim.exe --ready-sphere-demo --output build/ready-sphere.csv
.\julia_desktop\julia_desktop.exe --verify-ready-sphere build/ready-sphere-gpu mixed
```

Режим проверки OpenGL принимает `30`, `144` или `mixed` и записывает потиковую
трассу `ready-sphere.csv` с зазорами подушечек и состоянием опоры, а также кадр
переноса. В режиме `mixed` сохраняются крупные планы подхода, смыкания,
удержания и раннего отсоединения в Full Window и Desktop Avatar.

## Сцена с кубом

`--ready-cube-demo` запускает три цикла. На Original в Idle взгляд направлен на активную
камеру. Куб появляется, глаза переводятся на него, затем голова и корпус
поворачиваются при переходе в Ready. Рафталия берёт куб левой рукой, слегка
приподнимает и поворачивает его. Куб гаснет при отходе открытой руки. После
подтверждённого разделения восстанавливаются движение Idle и взгляд в камеру.
У 4А поворачиваются голова и корпус, процедурное управление глазами недоступно.

```powershell
.\julia_desktop\julia_desktop.exe --window --no-save --ready-cube-demo
.\julia_desktop\julia_desktop.exe --desktop --no-save --ready-cube-demo
.\build\vs-release\apps\julia_body_sim\julia_body_sim.exe --ready-cube-demo --output build/ready-cube.csv
.\julia_desktop\julia_desktop.exe --verify-ready-cube build/ready-cube-gpu mixed
```

F10 переключает режим окна, Pause приостанавливает тики. Ctrl+Delete отменяет
текущее движение руки. Enter после остановки раннего Reach убирает свободный
куб и возвращает персонажа в Idle. При отмене переноса Enter сначала запускает
проверенное отпускание. В обоих случаях сценарий повторяет прерванный цикл.
В заголовке видны результат действия и число завершённых циклов.

Проверочные интервалы `30`, `144` и `mixed` используют тот же вход взгляда, что
и симулятор. `mixed` сохраняет кадры обоих режимов, в том числе крупные планы
и кадр между тиками, а также проверяет взаимное перекрытие кисти и куба.

## Сборка и автоматические проверки

```powershell
.\tools\setup-physics.ps1
.\tools\build.ps1 -UseInstalledDependencies
```

`setup-physics.ps1` устанавливает проверенный по SHA-256 MuJoCo 3.3.7. Для
первой установки vcpkg-зависимостей запустите `build.ps1` без
`-UseInstalledDependencies`. `-Clean` заново настраивает CMake и перекомпилирует
проект. Release и Debug по умолчанию обновляют `julia_desktop/` и используют
общий каталог `build/vs-release/vcpkg_installed`. Для самостоятельной
desktop-сборки задайте абсолютный `-DJULIA_DESKTOP_RUNTIME_DIR=...` при
конфигурации другого дерева. Её EXE, DLL и ресурсы попадут в этот каталог.

Команды для Visual Studio Developer PowerShell с заданным `VCPKG_ROOT`.

```powershell
cmake --preset vs-release -DVCPKG_MANIFEST_INSTALL=OFF
cmake --build --preset build-release --parallel 4
ctest --preset test-release -N

cmake --preset cpu-release -DJULIA_BUILD_PHYSICS=ON
cmake --build --preset build-cpu-release --parallel 4
cmake --preset cpu-release -B build/cpu-no-physics -DJULIA_BUILD_PHYSICS=OFF
cmake --build build/cpu-no-physics --parallel 4
```

CPU-конфигурации собирают импорт, анимацию, кинематику и свои тесты без OpenGL.
`JULIA_BUILD_PHYSICS=OFF` отключает MuJoCo, физические стенды и их тесты.
Для desktop-тестов нужна Windows-сессия с рабочим OpenGL.

Обычный CTest пишет в `build/<сборка>/verification`. `build.ps1` очищает этот
каталог перед тестами и после успеха. `-KeepDiagnostics` сохраняет результаты,
при ошибке они сохраняются автоматически. Журнал CTest доступен в
`build/<сборка>/Testing/Temporary/LastTest.log`.

Для проверки без записи в стандартные каталоги используйте отдельный запуск.
Скрипт пишет журнал, JUnit и результат наблюдения за фактическими записями.
Тесты используют собственные настройки окна.

```powershell
$run = 'build/verification-' + (Get-Date -Format 'yyyyMMdd-HHmmss')
python -B tools/stage7d_ctest.py --build build/vs-release --output $run
```

Для CPU укажите `--build build/cpu-release` или `--build build/cpu-no-physics`.

После конфигурации всех трёх деревьев можно проверить архиватор и перенаправление
результатов. Последняя проверка наблюдает за всем рабочим каталогом. Для чистого
измерения завершите другие сборки и прогоны, пишущие в проект.

```powershell
python -B tests/test_archive_diagnostics.py
python -B tools/check-doc-links.py
python -B tests/test_diagnostic_isolation.py --output ("build/isolation-" + (Get-Date -Format yyyyMMdd-HHmmss))
```

## Ручная диагностика

Физические стенды требуют явный каталог в `--output` или `--verify`. Для
короткой проверки свободного тела после Release-сборки используйте новый
каталог. При прямом запуске тестового EXE с артефактами передайте каталог первым
позиционным аргументом.

```powershell
$run = 'build/diagnostics/manual-drop-' + (Get-Date -Format 'yyyyMMdd-HHmmss')
.\build\vs-release\apps\julia_body_physics\julia_body_physics.exe --case drop --ticks 10 --output $run
```

Полные опыты могут создавать сотни мегабайт трасс. [Границы модели](architecture.md).
[Исторические команды и сценарии Stage 7K](body_core_stage7k.md).

```powershell
$run = 'build/diagnostics/manual-camera-' + (Get-Date -Format 'yyyyMMdd-HHmmss')
.\julia_desktop\julia_desktop.exe --verify $run
```

Крупные планы обеих кистей снимает отдельный режим. Он сохраняет позы покоя,
bind и раскрытия с четырёх сторон, изолированные сгибы суставов, движения
большого пальца, оппозицию и последовательность «покой → раскрытие → покой».

```powershell
$run = 'build/diagnostics/hands-' + (Get-Date -Format 'yyyyMMdd-HHmmss')
.\julia_desktop\julia_desktop.exe --verify-hands $run
```

`--verify` проверяет callbacks и 120 кадров, `--verify-display` проверяет альфу,
композицию, клипы, F9/F10 и сохранение сцены. Передавайте новый каталог и для
`--verify-display`, `--verify-animations` и `--verify-eyes`. Режимы
`--review-animations` и `--review-eyes` выполняют проверки в видимом окне.
[Очистка и восстановление истории](maintenance_audit.md).
