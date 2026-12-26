#pragma once

// Минимальный харнесс для unit-тестов без внешних зависимостей.
// Тест — это обычный исполняемый файл, возвращающий число проваленных
// проверок (0 == успех), что напрямую понятно CTest.

#include <cstdio>

namespace julia_test
{
    inline bool hasOutputDirectoryArgument(int argc, char** argv)
    {
        if (argc > 1 && argv[1][0] != '\0') return true;
        std::fputs("Provide an output directory as the first argument.\n", stderr);
        return false;
    }

    inline int& failureCount()
    {
        static int count = 0;
        return count;
    }

    // Вердикт для текстового отчёта. JULIA_CHECK не прерывает тест, поэтому
    // литерал "PASS" попал бы в отчёт и после провала. since — значение
    // failureCount() в начале раздела; без аргумента оценивается весь тест.
    inline const char* verdict(int since = 0)
    {
        return failureCount() == since ? "PASS" : "FAIL";
    }
}

#define JULIA_CHECK(condition)                                              \
    do                                                                      \
    {                                                                       \
        if (!(condition))                                                   \
        {                                                                   \
            std::printf("FAIL: %s (%s:%d)\n", #condition, __FILE__, __LINE__); \
            ++julia_test::failureCount();                                   \
        }                                                                   \
    } while (false)

#define JULIA_TEST_RESULT() (julia_test::failureCount())
