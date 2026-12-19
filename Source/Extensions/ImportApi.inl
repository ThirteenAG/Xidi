/***************************************************************************************************
 * Xidi
 *   DirectInput interface for XInput controllers.
 ***************************************************************************************************
 * Fork extension. Kept out of the upstream source files so that upstream changes merge cleanly.
 ***********************************************************************************************//**
 * @file ImportApi.inl
 *   Loading of the system libraries whose functions Xidi imports. With DLL redirection on (the
 *   machine-wide DevOverrideEnable setting), Windows takes a library of the same name from the
 *   application's folder even for a full path. That is Xidi's own forwarder, or a proxy that
 *   forwards to Xidi, so the imported functions would call Xidi again until the stack runs out.
 *   Included by ImportApiDirectInput.cpp and ImportApiWinMM.cpp at file scope, after their other
 *   includes.
 **************************************************************************************************/

#include <winternl.h>

#include "ApiWindows.h"

namespace Xidi
{
  namespace Extensions
  {
    /// Loads a system library from its full path with DLL redirection off for this load. Other
    /// threads loading a library at the same time get the default search, which is harmless.
    /// @param [in] libraryPath Full path of the library in the system folder.
    /// @return Handle of the loaded library, or `nullptr` on failure.
    static HMODULE LoadSystemLibrary(LPCWSTR libraryPath)
    {
      constexpr LONG kDllRedirectionLocal = 0x1000; // RTL_USER_PROC_DLL_REDIRECTION_LOCAL
      volatile LONG* const processFlags = reinterpret_cast<volatile LONG*>(
          reinterpret_cast<BYTE*>(NtCurrentTeb()->ProcessEnvironmentBlock->ProcessParameters) + 8);

      const bool redirected =
          (0 != (InterlockedAnd(processFlags, ~kDllRedirectionLocal) & kDllRedirectionLocal));
      HMODULE loadedLibrary = LoadLibraryEx(libraryPath, nullptr, 0);
      const DWORD error = GetLastError();
      if (redirected) InterlockedOr(processFlags, kDllRedirectionLocal);
      SetLastError(error);
      return loadedLibrary;
    }
  } // namespace Extensions
} // namespace Xidi
