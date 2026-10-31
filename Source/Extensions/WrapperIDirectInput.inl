/***************************************************************************************************
 * Xidi
 *   DirectInput interface for XInput controllers.
 ***************************************************************************************************
 * Fork extension. Kept out of the upstream source files so that upstream changes merge cleanly.
 ***********************************************************************************************//**
 * @file WrapperIDirectInput.inl
 *   Support for IDirectInput8::EnumDevicesBySemantics. System devices are enumerated by the
 *   system with the devices handled by Xidi filtered out, and Xidi's virtual controllers are
 *   added to the enumeration if they can map at least one of the requested actions. Some
 *   applications refuse to use DirectInput at all if the call fails. Included by
 *   WrapperIDirectInput.cpp at file scope, after its other includes.
 **************************************************************************************************/

#include <memory>
#include <new>
#include <type_traits>
#include <vector>

#include <Infra/Core/Message.h>
#include <Infra/Core/TemporaryBuffer.h>

#include "ApiDirectInput.h"
#include "ApiWindows.h"
#include "ControllerIdentification.h"
#include "PhysicalController.h"
#include "Strings.h"

namespace Xidi
{
  namespace Extensions
  {
    /// Holds the state of an EnumDevicesBySemantics call while the devices to present are
    /// collected. Devices are presented to the application only after collection is complete,
    /// because the order in which they are presented depends on all of them.
    template <EDirectInputVersion diVersion> struct SEnumDevicesBySemanticsState
    {
      /// Device interface type passed to the application callback.
      using TDevice = typename DirectInputTypes<diVersion>::IDirectInputDeviceCompatType;

      /// Device instance information type passed to the application callback.
      using TDeviceInstance = typename DirectInputTypes<diVersion>::DeviceInstanceType;

      /// One device to be presented to the application.
      struct SDevice
      {
        /// Device instance information.
        TDeviceInstance instance;

        /// Device interface, holding a reference for as long as this object exists.
        std::shared_ptr<TDevice> device;

        /// Flags to pass to the application callback.
        DWORD flags;
      };

      /// Underlying IDirectInput object that is performing the system enumeration.
      typename DirectInputTypes<diVersion>::IDirectInputType* underlyingDIObject;

      /// Wrapper IDirectInput object, used to create virtual controller devices.
      typename DirectInputTypes<diVersion>::IDirectInputType* wrapperDIObject;

      /// Application-supplied user name.
      typename DirectInputTypes<diVersion>::ConstStringType userName;

      /// Application-supplied action format.
      typename DirectInputTypes<diVersion>::ActionFormatType* actionFormat;

      /// System devices not handled by Xidi.
      std::vector<SDevice> systemDevices;

      /// Virtual controllers that can map at least one of the requested actions.
      std::vector<SDevice> virtualDevices;

      /// Whether the system presented at least one device handled by Xidi.
      bool physicalControllerPresent = false;

      /// First error encountered during collection.
      HRESULT failure = DI_OK;

      /// Callback for the system enumeration. Hides devices supported by the configured physical
      /// controller backend and collects everything else. Parameters are the same as for the
      /// application-supplied callback.
      static BOOL __stdcall CollectSystemDevice(
          const TDeviceInstance* lpddi,
          TDevice* lpdid,
          DWORD dwFlags,
          DWORD dwRemaining,
          LPVOID pvRef)
      {
        SEnumDevicesBySemanticsState* const state =
            static_cast<SEnumDevicesBySemanticsState*>(pvRef);

        if (true ==
            DoesDirectInputControllerSupportConfiguredBackend<diVersion>(
                state->underlyingDIObject, lpddi->guidInstance))
        {
          if (Infra::Message::WillOutputMessageOfSeverity(Infra::Message::ESeverity::Debug))
          {
            Infra::Message::OutputFormatted(
                Infra::Message::ESeverity::Debug,
                L"EnumDevicesBySemantics: DirectInput device \"%s\" with instance GUID %s supports physical controller backend \"%.*s\" and will not be presented to the application.",
                Infra::TemporaryString(lpddi->tszProductName).AsCString(),
                Strings::GuidToString(lpddi->guidInstance).AsCString(),
                static_cast<int>(Controller::GetPhysicalControllerBackend()->PluginName().length()),
                Controller::GetPhysicalControllerBackend()->PluginName().data());
          }

          state->physicalControllerPresent = true;
          return DIENUM_CONTINUE;
        }

        try
        {
          lpdid->AddRef();
          std::shared_ptr<TDevice> device(
              lpdid,
              [](TDevice* device)
              {
                device->Release();
              });
          state->systemDevices.push_back({*lpddi, std::move(device), dwFlags});
        }
        catch (const std::bad_alloc&)
        {
          state->failure = E_OUTOFMEMORY;
          return DIENUM_STOP;
        }

        return DIENUM_CONTINUE;
      }

      /// Callback for the virtual controller enumeration. Creates the device and collects it if
      /// it can map at least one of the requested actions.
      /// @param [in] lpddi Virtual controller instance information.
      /// @param [in] pvRef Pointer to the enumeration state.
      /// @return Whether to continue the enumeration.
      static BOOL __stdcall CollectVirtualDevice(const TDeviceInstance* lpddi, LPVOID pvRef)
      {
        SEnumDevicesBySemanticsState* const state =
            static_cast<SEnumDevicesBySemanticsState*>(pvRef);

        typename DirectInputTypes<diVersion>::IDirectInputDeviceType* createdDevice = nullptr;
        const HRESULT createResult =
            state->wrapperDIObject->CreateDevice(lpddi->guidInstance, &createdDevice, nullptr);
        if (FAILED(createResult))
        {
          state->failure = createResult;
          return DIENUM_STOP;
        }

        std::shared_ptr<TDevice> device(
            createdDevice,
            [](TDevice* device)
            {
              device->Release();
            });

        try
        {
          // Build the action map on a copy so that the application's action format is unchanged.
          using TAction = std::remove_reference_t<decltype(state->actionFormat->rgoAction[0])>;
          std::vector<TAction> actions(
              state->actionFormat->rgoAction,
              state->actionFormat->rgoAction + state->actionFormat->dwNumActions);
          auto actionFormat = *state->actionFormat;
          actionFormat.rgoAction = actions.data();

          const HRESULT buildResult =
              device->BuildActionMap(&actionFormat, state->userName, DIDBAM_DEFAULT);
          if (FAILED(buildResult))
          {
            state->failure = buildResult;
            return DIENUM_STOP;
          }

          if (DI_NOEFFECT == buildResult)
          {
            if (Infra::Message::WillOutputMessageOfSeverity(Infra::Message::ESeverity::Debug))
            {
              Infra::Message::OutputFormatted(
                  Infra::Message::ESeverity::Debug,
                  L"EnumDevicesBySemantics: Virtual controller with instance GUID %s maps none of the requested actions and will not be presented to the application.",
                  Strings::GuidToString(lpddi->guidInstance).AsCString());
            }

            return DIENUM_CONTINUE;
          }

          state->virtualDevices.push_back(
              {*lpddi, std::move(device), DIEDBS_MAPPEDPRI2 | DIEDBS_NEWDEVICE});
        }
        catch (const std::bad_alloc&)
        {
          state->failure = E_OUTOFMEMORY;
          return DIENUM_STOP;
        }

        return DIENUM_CONTINUE;
      }
    };

    /// Implements EnumDevicesBySemantics. Devices supported by the configured physical controller
    /// backend are replaced by Xidi's virtual controllers. Virtual controllers come first if such a
    /// device is present, otherwise after the other gaming devices. Keyboards and mice come last.
    /// Parameters other than the first two are the same as for
    /// IDirectInput8::EnumDevicesBySemantics.
    /// @param [in] wrapperDIObject Wrapper IDirectInput object, used to create virtual
    /// controllers.
    /// @param [in] underlyingDIObject Underlying IDirectInput object to which to forward the system
    /// enumeration.
    /// @return Result of the enumeration.
    template <EDirectInputVersion diVersion> static HRESULT EnumDevicesBySemanticsFiltered(
        typename DirectInputTypes<diVersion>::IDirectInputType* wrapperDIObject,
        typename DirectInputTypes<diVersion>::IDirectInputType* underlyingDIObject,
        typename DirectInputTypes<diVersion>::ConstStringType ptszUserName,
        typename DirectInputTypes<diVersion>::ActionFormatType* lpdiActionFormat,
        typename DirectInputTypes<diVersion>::EnumDevicesBySemanticsCallbackType lpCallback,
        LPVOID pvRef,
        DWORD dwFlags)
    {
      using TState = SEnumDevicesBySemanticsState<diVersion>;
      using TDevice = typename TState::SDevice;

      if ((nullptr == lpdiActionFormat) || (nullptr == lpCallback) ||
          (sizeof(*lpdiActionFormat) != lpdiActionFormat->dwSize) ||
          (sizeof(lpdiActionFormat->rgoAction[0]) != lpdiActionFormat->dwActionSize) ||
          (0 == lpdiActionFormat->dwNumActions) || (nullptr == lpdiActionFormat->rgoAction))
      {
        Infra::Message::Output(
            Infra::Message::ESeverity::Warning,
            L"EnumDevicesBySemantics: Invalid action format or callback.");
        return DIERR_INVALIDPARAM;
      }

      TState state = {
          .underlyingDIObject = underlyingDIObject,
          .wrapperDIObject = wrapperDIObject,
          .userName = ptszUserName,
          .actionFormat = lpdiActionFormat};

      const HRESULT systemResult = underlyingDIObject->EnumDevicesBySemantics(
          ptszUserName, lpdiActionFormat, &TState::CollectSystemDevice, &state, dwFlags);
      if (FAILED(systemResult)) state.failure = systemResult;

      if (SUCCEEDED(state.failure) &&
          (0 == (dwFlags & (DIEDBSFL_NONGAMINGDEVICES | DIEDBSFL_MULTIMICEKEYBOARDS))))
      {
        EnumerateVirtualControllers<diVersion>(
            &TState::CollectVirtualDevice, &state, (0 != (dwFlags & DIEDBSFL_FORCEFEEDBACK)));
      }

      if (FAILED(state.failure))
      {
        Infra::Message::OutputFormatted(
            Infra::Message::ESeverity::Warning,
            L"EnumDevicesBySemantics: Failed to collect devices, result = 0x%08x.",
            static_cast<unsigned int>(state.failure));
        return state.failure;
      }

      const auto isGamingDevice = [](const TDevice& device) -> bool
      {
        const DWORD deviceType = GET_DIDEVICE_TYPE(device.instance.dwDevType);
        return (DI8DEVTYPE_KEYBOARD != deviceType) && (DI8DEVTYPE_MOUSE != deviceType);
      };

      std::vector<TDevice*> orderedDevices;
      const auto addVirtualDevices = [&state, &orderedDevices]() -> void
      {
        for (auto& device : state.virtualDevices)
          orderedDevices.push_back(&device);
      };

      if (true == state.physicalControllerPresent) addVirtualDevices();
      for (auto& device : state.systemDevices)
      {
        if (true == isGamingDevice(device)) orderedDevices.push_back(&device);
      }
      if (false == state.physicalControllerPresent) addVirtualDevices();
      for (auto& device : state.systemDevices)
      {
        if (false == isGamingDevice(device)) orderedDevices.push_back(&device);
      }

      Infra::Message::OutputFormatted(
          Infra::Message::ESeverity::Info,
          L"EnumDevicesBySemantics: Presenting %u virtual controller(s) and %u system device(s) to the application, with devices supported by physical controller backend \"%.*s\" filtered out.",
          static_cast<unsigned int>(state.virtualDevices.size()),
          static_cast<unsigned int>(state.systemDevices.size()),
          static_cast<int>(Controller::GetPhysicalControllerBackend()->PluginName().length()),
          Controller::GetPhysicalControllerBackend()->PluginName().data());

      for (size_t i = 0; i < orderedDevices.size(); ++i)
      {
        TDevice& device = *orderedDevices[i];
        const BOOL callbackResult = lpCallback(
            &device.instance,
            device.device.get(),
            device.flags,
            static_cast<DWORD>(orderedDevices.size() - i - 1),
            pvRef);
        if (DIENUM_CONTINUE != callbackResult) break;
      }

      return DI_OK;
    }
  } // namespace Extensions
} // namespace Xidi
