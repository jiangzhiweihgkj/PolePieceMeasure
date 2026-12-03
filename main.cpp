#include "PolePieceMeasureWin.h"
#include <QtWidgets/QApplication>
#include <QSharedMemory>
#include <QSystemSemaphore>

#include <windows.h>
#include <Dbghelp.h>
#include <delayimp.h>
#include <cstdio>
#include <cstdlib>
#include <cwchar>
#include <exception>

#pragma comment(lib, "Dbghelp.lib")

namespace
{
volatile LONG g_crashHandling = 0;

void makeCrashFilePath(wchar_t* path, size_t pathLength, const wchar_t* extension)
{
    wchar_t exePath[MAX_PATH] = {};
    GetModuleFileNameW(nullptr, exePath, MAX_PATH);

    wchar_t directory[MAX_PATH] = {};
    wcscpy_s(directory, exePath);
    wchar_t* separator = wcsrchr(directory, L'\\');
    if (separator != nullptr)
    {
        *separator = L'\0';
    }

    wchar_t crashDirectory[MAX_PATH] = {};
    swprintf_s(crashDirectory, L"%s\\crashdump", directory);
    CreateDirectoryW(crashDirectory, nullptr);

    SYSTEMTIME now = {};
    GetLocalTime(&now);
    swprintf_s(path, pathLength,
        L"%s\\PolePieceMeasureWin_%04u%02u%02u_%02u%02u%02u_pid%lu%s",
        crashDirectory, now.wYear, now.wMonth, now.wDay,
        now.wHour, now.wMinute, now.wSecond, GetCurrentProcessId(), extension);
}

LONG WINAPI crashExceptionFilter(EXCEPTION_POINTERS* exceptionInfo)
{
    if (InterlockedExchange(&g_crashHandling, 1) != 0)
    {
        return EXCEPTION_EXECUTE_HANDLER;
    }

    DWORD exceptionCode = 0;
    void* exceptionAddress = nullptr;
    if (exceptionInfo != nullptr && exceptionInfo->ExceptionRecord != nullptr)
    {
        exceptionCode = exceptionInfo->ExceptionRecord->ExceptionCode;
        exceptionAddress = exceptionInfo->ExceptionRecord->ExceptionAddress;
    }

    wchar_t dumpPath[MAX_PATH] = {};
    makeCrashFilePath(dumpPath, MAX_PATH, L".dmp");

    HANDLE dumpFile = CreateFileW(dumpPath, GENERIC_WRITE, 0, nullptr,
                                  CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (dumpFile != INVALID_HANDLE_VALUE)
    {
        MINIDUMP_EXCEPTION_INFORMATION dumpInfo = {};
        dumpInfo.ThreadId = GetCurrentThreadId();
        dumpInfo.ExceptionPointers = exceptionInfo;
        dumpInfo.ClientPointers = FALSE;

        MiniDumpWriteDump(GetCurrentProcess(), GetCurrentProcessId(), dumpFile,
                          static_cast<MINIDUMP_TYPE>(MiniDumpWithDataSegs | MiniDumpWithHandleData),
                          exceptionInfo != nullptr ? &dumpInfo : nullptr, nullptr, nullptr);
        CloseHandle(dumpFile);
    }

    wchar_t faultingModulePath[MAX_PATH] = {};
    DWORD64 faultingOffset = 0;
    HMODULE faultingModule = nullptr;
    if (exceptionAddress != nullptr
        && GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                              reinterpret_cast<LPCWSTR>(exceptionAddress), &faultingModule) != 0
        && faultingModule != nullptr)
    {
        GetModuleFileNameW(faultingModule, faultingModulePath, MAX_PATH);
        faultingOffset = static_cast<DWORD64>(reinterpret_cast<BYTE*>(exceptionAddress)
                                              - reinterpret_cast<BYTE*>(faultingModule));
    }

    wchar_t logPath[MAX_PATH] = {};
    makeCrashFilePath(logPath, MAX_PATH, L".txt");
    HANDLE logFile = CreateFileW(logPath, GENERIC_WRITE, 0, nullptr,
                                 CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (logFile != INVALID_HANDLE_VALUE)
    {
        char text[4096] = {};
        int used = sprintf_s(text, sizeof(text),
            "ExceptionCode: 0x%08lX\r\n"
            "ExceptionAddress: %p\r\n"
            "FaultingModule: %ls\r\n"
            "FaultingOffset: 0x%llX\r\n"
            "ProcessId: %lu\r\n"
            "ThreadId: %lu\r\n"
            "DumpFile: %ls\r\n",
            exceptionCode, exceptionAddress,
            faultingModulePath[0] != L'\0' ? faultingModulePath : L"(unknown)",
            static_cast<unsigned long long>(faultingOffset),
            GetCurrentProcessId(), GetCurrentThreadId(), dumpPath);
        if (used < 0)
        {
            used = 0;
        }

        if (exceptionInfo != nullptr && exceptionInfo->ExceptionRecord != nullptr)
        {
            const EXCEPTION_RECORD* record = exceptionInfo->ExceptionRecord;
            for (DWORD i = 0; i < record->NumberParameters && i < EXCEPTION_MAXIMUM_PARAMETERS; ++i)
            {
                const int length = sprintf_s(text + used, sizeof(text) - used,
                    "ExceptionInformation[%lu]: 0x%016llX\r\n",
                    i, static_cast<unsigned long long>(record->ExceptionInformation[i]));
                if (length > 0)
                {
                    used += length;
                }
            }

            if ((record->ExceptionCode == 0xC06D007Eu || record->ExceptionCode == 0xC06D007Fu)
                && record->NumberParameters >= 1)
            {
                __try
                {
                    const DelayLoadInfo* delayInfo = reinterpret_cast<const DelayLoadInfo*>(
                        record->ExceptionInformation[0]);
                    const char* missingDll = delayInfo != nullptr ? delayInfo->szDll : nullptr;
                    const char* procedure = nullptr;
                    if (delayInfo != nullptr && delayInfo->dlp.fImportByName)
                    {
                        procedure = delayInfo->dlp.szProcName;
                    }
                    const int length = sprintf_s(text + used, sizeof(text) - used,
                        "DelayLoadFailed: dll=%s, procedure=%s\r\n",
                        missingDll != nullptr ? missingDll : "(unknown)",
                        procedure != nullptr ? procedure : "(by ordinal)");
                    if (length > 0)
                    {
                        used += length;
                    }
                }
                __except (EXCEPTION_EXECUTE_HANDLER)
                {
                }
            }
        }

        DWORD written = 0;
        WriteFile(logFile, text, static_cast<DWORD>(used), &written, nullptr);
        CloseHandle(logFile);
    }

    wchar_t message[1024] = {};
    swprintf_s(message,
        L"程序发生异常，已生成崩溃文件：\n%ls\n\n异常代码：0x%08lX\n请将该文件反馈给开发人员。",
        dumpPath, exceptionCode);
    MessageBoxW(nullptr, message, L"程序异常", MB_ICONERROR | MB_OK);

    return EXCEPTION_EXECUTE_HANDLER;
}

void crashTerminateHandler()
{
    RaiseException(0xE0000001u, EXCEPTION_NONCONTINUABLE, 0, nullptr);
}

void crashInvalidParameterHandler(const wchar_t*, const wchar_t*, const wchar_t*, unsigned int, uintptr_t)
{
    RaiseException(0xE0000002u, EXCEPTION_NONCONTINUABLE, 0, nullptr);
}

void crashPureCallHandler()
{
    RaiseException(0xE0000003u, EXCEPTION_NONCONTINUABLE, 0, nullptr);
}

void installCrashProtection()
{
    SetUnhandledExceptionFilter(crashExceptionFilter);
    std::set_terminate(crashTerminateHandler);
    _set_invalid_parameter_handler(crashInvalidParameterHandler);
    _set_purecall_handler(crashPureCallHandler);
}
}

int main(int argc, char *argv[])
{
    installCrashProtection();

    QApplication app(argc, argv);  app.setWindowIcon(QIcon(":/icon/HGTECH.ico"));

    /* 1. 先抢一个“系统信号量”，防止 QSharedMemory 段异常时死锁 */
    QSystemSemaphore sema("myAppSema", 1);   // 名字随便起，保持唯一
    sema.acquire();                            // 拿到通行证

    /* 2. 尝试创建共享内存段 */
    QSharedMemory mem("myAppSharedMem");       // 关键：名字全局唯一
    bool alreadyRunning = true;
    if (mem.create(1)) {                       // 创建成功 → 第一个实例
        alreadyRunning = false;
    }
    else if (mem.error() == QSharedMemory::AlreadyExists) {
        /* 段已存在，再 attach 一下，看是不是真的有人在用 */
        if (mem.attach() && mem.lock() && mem.unlock() && mem.detach()) {
            alreadyRunning = true;             // 能 attach 说明真有人在用
        }
        else {
            // 段残留但无主，强行删掉再建
            mem.attach();
            mem.detach();
            alreadyRunning = !mem.create(1);
        }
    }

    sema.release();                            // 释放通行证

    /* 3. 如果已存在实例，弹提示并退出 */
    if (alreadyRunning) {
        QMessageBox::warning(nullptr, QStringLiteral("提示"),
            QStringLiteral("程序已经运行，请勿重复启动！"));
        return 0;
    }


    PolePieceMeasureWin window; 
   // window.show();
    window.showMaximized();
    return app.exec();
}
