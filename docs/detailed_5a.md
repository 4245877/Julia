# Detailed 4А в julia_desktop

Сборка по умолчанию открывает Original. Из `C:\Julia` можно сразу запустить любой из трёх режимов на опубликованном FBX. После каждого показа закройте окно клавишей Esc. Для смены вида нажмите F10 или замените `--window` на `--desktop`.

```powershell
$app = '.\julia_desktop\julia_desktop.exe'
$fbx = '.\deliverables\Detailed-4A\Detailed_4A.fbx'
& $app --window --idle --no-save $fbx
& $app --window --ready-sphere-demo --no-save $fbx
& $app --desktop --ready-cube-demo --no-save $fbx
```

Чтобы запускать 4А без пути, замените одну строку в [main.cpp](../apps/julia_desktop/main.cpp#L48) и пересоберите приложение.

```cpp
constexpr auto ActiveModel = CharacterModel::Detailed4A;
```

```powershell
# Developer PowerShell x64, готовое дерево Release
cmake --build build\vs-release --target julia_desktop
```

Значения `Original` и `Detailed` выбирают подготовленную исходную модель и v9 соответственно. Явный путь имеет приоритет. На Windows desktop проверяет SHA-256 4А, а ядро проверяет риг и сетку кожи с весами. Отсутствующий файл и изменённая модель по штатному пути 4А приводят к ошибке. Внешний FBX в комплект EXE не копируется.

Обе сцены выполняют три цикла и остаются в Idle. Сфера радиусом 22 мм рисуется оранжевым каркасом. Куб со стороной 36 мм появляется до перехода в Ready. Удержание кинематическое, только левой кистью после подготовки. Команды произвольного смыкания, O и захват правой рукой для 4А недоступны.

## Проверка

```powershell
cmake --build build\vs-release --target julia_test_detailed_4a
ctest --test-dir build\vs-release -C Release -R '^detailed_4a$' -V
& $app --verify-ready-sphere build\check5a-sphere mixed $fbx
& $app --verify-ready-cube build\check5a-cube mixed $fbx
```

[Тест чередования](../tests/test_detailed_4a.cpp) пропускается с кодом 77 только при отсутствии внешнего `deliverables\Detailed-4A\Detailed_4A.fbx`. Для проверок OpenGL задайте новые каталоги вывода. Без пути эти проверки сохраняют эталон Original. [Результаты 5А, кадры и восстановление файлов](../deliverables/Detailed-5A/README.md).
