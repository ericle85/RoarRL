#include <windows.h>
#include <cstdio>
#include <cwchar>

int wmain(int argc, wchar_t** argv) {
    if (argc < 4) return std::fwprintf(stderr, L"usage: monza_launch <dll> <exe> <args>\n"), 2;
    wchar_t command[4096];
    std::swprintf(command, 4096, L"\"%ls\" %ls", argv[2], argv[3]);
    STARTUPINFOW si{sizeof(si)};
    PROCESS_INFORMATION pi{};
    if (!CreateProcessW(argv[2], command, nullptr, nullptr, FALSE, CREATE_SUSPENDED, nullptr, nullptr, &si, &pi))
        return std::fwprintf(stderr, L"CreateProcess failed %lu\n", GetLastError()), 1;
    const size_t bytes = (std::wcslen(argv[1]) + 1) * sizeof(wchar_t);
    void* remote = VirtualAllocEx(pi.hProcess, nullptr, bytes, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    WriteProcessMemory(pi.hProcess, remote, argv[1], bytes, nullptr);
    auto loader = reinterpret_cast<LPTHREAD_START_ROUTINE>(GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "LoadLibraryW"));
    HANDLE thread = CreateRemoteThread(pi.hProcess, nullptr, 0, loader, remote, 0, nullptr);
    if (!thread) return TerminateProcess(pi.hProcess, 1), std::fwprintf(stderr, L"inject failed %lu\n", GetLastError()), 1;
    WaitForSingleObject(thread, INFINITE);
    DWORD module = 0;
    GetExitCodeThread(thread, &module);
    if (!module) return TerminateProcess(pi.hProcess, 1), std::fwprintf(stderr, L"LoadLibrary returned null\n"), 1;
    std::fwprintf(stderr, L"injected, resuming pid %lu\n", pi.dwProcessId);
    ResumeThread(pi.hThread);
    WaitForSingleObject(pi.hProcess, INFINITE);
    DWORD code = 0;
    GetExitCodeProcess(pi.hProcess, &code);
    return static_cast<int>(code);
}
