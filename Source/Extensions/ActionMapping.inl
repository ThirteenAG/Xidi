/***************************************************************************************************
 * Xidi
 *   DirectInput interface for XInput controllers.
 ***************************************************************************************************
 * Fork extension. Kept out of the upstream source files so that upstream changes merge cleanly.
 ***********************************************************************************************//**
 * @file ActionMapping.inl
 *   Support for DirectInput action mapping (IDirectInputDevice8::BuildActionMap and
 *   SetActionMap) on virtual controllers. Generic "any" semantics are mapped to virtual
 *   controller elements, and the application data of each action is reported with buffered
 *   events. Included by VirtualDirectInputDevice.cpp at file scope, after its other includes.
 **************************************************************************************************/

#include <cstdint>
#include <optional>
#include <set>
#include <vector>

#include <Infra/Core/Message.h>

#include "ApiDirectInput.h"
#include "ApiWindows.h"
#include "VirtualControllerTypes.h"

namespace Xidi
{
  namespace Extensions
  {
    /// Identifies the virtual controller element that corresponds to a generic action semantic.
    /// Only the device-independent "any" semantics are supported, because a virtual controller
    /// has no genre-specific controls.
    /// @param [in] semantic Action semantic.
    /// @param [in] capabilities Capabilities of the virtual controller.
    /// @return Identifier of the matching element, if the semantic maps to one.
    inline std::optional<Controller::SElementIdentifier> ActionSemanticToElement(
        DWORD semantic, const Controller::SCapabilities& capabilities)
    {
      constexpr DWORD kSemanticFamilyMask = 0xffffff00;
      constexpr DWORD kSemanticInstanceMask = 0x000000ff;

      const DWORD family = semantic & kSemanticFamilyMask;
      const DWORD instance = semantic & kSemanticInstanceMask;

      if ((family == (DIBUTTON_ANY(0) & kSemanticFamilyMask)) &&
          (instance < capabilities.numButtons))
      {
        return Controller::SElementIdentifier{
            .type = Controller::EElementType::Button,
            .button = static_cast<Controller::EButton>(instance)};
      }

      if ((DIPOV_ANY_1 == semantic) && (true == capabilities.hasPov))
        return Controller::SElementIdentifier{.type = Controller::EElementType::Pov};

      if ((family == (DIAXIS_ANY_1 & kSemanticFamilyMask)) && (instance > 0) &&
          (instance <= capabilities.numAxes))
      {
        return Controller::SElementIdentifier{
            .type = Controller::EElementType::Axis,
            .axis = capabilities.axisCapabilities[instance - 1].type};
      }

      // Semantics for specific axes, in virtual controller axis order.
      constexpr DWORD kAxisSemantics[] = {
          DIAXIS_ANY_X_1,
          DIAXIS_ANY_Y_1,
          DIAXIS_ANY_Z_1,
          DIAXIS_ANY_R_1,
          DIAXIS_ANY_U_1,
          DIAXIS_ANY_V_1};
      static_assert(
          static_cast<size_t>(Controller::EAxis::Count) == _countof(kAxisSemantics),
          "Axis semantics do not match the virtual controller axes.");

      for (size_t i = 0; i < _countof(kAxisSemantics); ++i)
      {
        if (kAxisSemantics[i] == semantic)
        {
          return Controller::SElementIdentifier{
              .type = Controller::EElementType::Axis, .axis = static_cast<Controller::EAxis>(i)};
        }
      }

      return std::nullopt;
    }

    /// Checks that an application-supplied action format is structurally valid.
    /// @tparam ActionFormatType DirectInput action format structure type.
    /// @param [in] actionFormat Action format to check.
    /// @return Whether the action format is valid.
    template <typename ActionFormatType> static bool IsActionFormatValid(
        const ActionFormatType* actionFormat)
    {
      return (nullptr != actionFormat) && (sizeof(ActionFormatType) == actionFormat->dwSize) &&
          (sizeof(actionFormat->rgoAction[0]) == actionFormat->dwActionSize) &&
          ((0 == actionFormat->dwNumActions) || (nullptr != actionFormat->rgoAction)) &&
          (actionFormat->dwNumActions <= (UINT32_MAX / sizeof(DWORD)));
    }

    /// Implements IDirectInputDevice8::BuildActionMap for a virtual controller.
    /// @tparam diVersion DirectInput version of the device.
    /// @tparam DeviceType Virtual controller device type.
    /// @param [in] device Virtual controller device.
    /// @param [in,out] lpdiaf Application-supplied action format, updated with the mapping.
    /// @param [in] dwFlags Application-supplied flags.
    /// @return DI_OK if at least one action is mapped, DI_NOEFFECT if none is, or an error code.
    template <EDirectInputVersion diVersion, typename DeviceType> static HRESULT BuildActionMap(
        DeviceType* device,
        typename DirectInputTypes<diVersion>::ActionFormatType* lpdiaf,
        DWORD dwFlags)
    {
      if ((false == IsActionFormatValid(lpdiaf)) ||
          (0 != (dwFlags & ~(DIDBAM_PRESERVE | DIDBAM_INITIALIZE | DIDBAM_HWDEFAULTS))))
        return DIERR_INVALIDPARAM;

      typename DirectInputTypes<diVersion>::DeviceInstanceType deviceInstance = {
          .dwSize = sizeof(deviceInstance)};
      if (FAILED(device->GetDeviceInfo(&deviceInstance))) return DIERR_GENERIC;

      const Controller::SCapabilities& capabilities =
          device->GetVirtualController().GetCapabilities();
      std::set<DWORD> usedObjects;
      unsigned int numMappedActions = 0;

      for (DWORD i = 0; i < lpdiaf->dwNumActions; ++i)
      {
        auto& action = lpdiaf->rgoAction[i];

        if (0 != (action.dwFlags & DIA_APPNOMAP))
        {
          action.dwHow = DIAH_UNMAPPED;
          continue;
        }

        // Keep mappings chosen by the application, or preserved from an earlier call, if they
        // refer to an element of this device.
        if ((0 != (action.dwFlags & (DIA_APPMAPPED | DIA_APPFIXED))) ||
            ((0 != (dwFlags & DIDBAM_PRESERVE)) && (DIAH_UNMAPPED != action.dwHow)))
        {
          if ((action.guidInstance == deviceInstance.guidInstance) &&
              device->IdentifyElement(action.dwObjID, DIPH_BYID).has_value())
          {
            usedObjects.insert(action.dwObjID);
            if (0 != (action.dwFlags & (DIA_APPMAPPED | DIA_APPFIXED)))
              action.dwHow = DIAH_APPREQUESTED;
            numMappedActions += 1;
          }
          else
          {
            action.dwHow = DIAH_UNMAPPED;
          }

          continue;
        }

        action.guidInstance = GUID_NULL;
        action.dwObjID = 0;
        action.dwHow = DIAH_UNMAPPED;

        const auto element = ActionSemanticToElement(action.dwSemantic, capabilities);
        if (false == element.has_value()) continue;

        const auto objectId = device->IdentifyObjectById(element.value());
        if ((false == objectId.has_value()) ||
            (false == usedObjects.insert(objectId.value()).second))
          continue;

        action.guidInstance = deviceInstance.guidInstance;
        action.dwObjID = objectId.value();
        action.dwHow = DIAH_DEFAULT;
        numMappedActions += 1;
      }

      Infra::Message::OutputFormatted(
          Infra::Message::ESeverity::Debug,
          L"BuildActionMap: Mapped %u of %u action(s) to virtual controller elements.",
          numMappedActions,
          static_cast<unsigned int>(lpdiaf->dwNumActions));

      return ((0 != numMappedActions) ? DI_OK : DI_NOEFFECT);
    }

    /// Implements IDirectInputDevice8::SetActionMap for a virtual controller. Sets a data format
    /// with one DWORD per action, the buffer size and the axis range requested by the action
    /// format, and records the application data of each mapped action by data format offset.
    /// @tparam diVersion DirectInput version of the device.
    /// @tparam DeviceType Virtual controller device type.
    /// @tparam ApplicationDataMapType Map from data format offset to action application data.
    /// @param [in] device Virtual controller device.
    /// @param [in] lpdiActionFormat Application-supplied action format.
    /// @param [in] dwFlags Application-supplied flags.
    /// @param [out] applicationData Receives the application data of the mapped actions.
    /// @return DI_OK if at least one action is mapped, DI_NOEFFECT if none is, or an error code.
    template <EDirectInputVersion diVersion, typename DeviceType, typename ApplicationDataMapType>
    static HRESULT SetActionMap(
        DeviceType* device,
        typename DirectInputTypes<diVersion>::ActionFormatType* lpdiActionFormat,
        DWORD dwFlags,
        ApplicationDataMapType& applicationData)
    {
      if ((false == IsActionFormatValid(lpdiActionFormat)) ||
          (0 != (dwFlags & ~(DIDSAM_NOUSER | DIDSAM_FORCESAVE))) ||
          (lpdiActionFormat->dwDataSize < (lpdiActionFormat->dwNumActions * sizeof(DWORD))))
        return DIERR_INVALIDPARAM;

      typename DirectInputTypes<diVersion>::DeviceInstanceType deviceInstance = {
          .dwSize = sizeof(deviceInstance)};
      if (FAILED(device->GetDeviceInfo(&deviceInstance))) return DIERR_GENERIC;

      std::vector<DIOBJECTDATAFORMAT> objectFormats;
      ApplicationDataMapType mappedApplicationData;
      std::set<DWORD> usedObjects;

      for (DWORD i = 0; i < lpdiActionFormat->dwNumActions; ++i)
      {
        const auto& action = lpdiActionFormat->rgoAction[i];
        if ((action.guidInstance != deviceInstance.guidInstance) ||
            (0 != (action.dwFlags & DIA_APPNOMAP)))
          continue;

        if ((false == device->IdentifyElement(action.dwObjID, DIPH_BYID).has_value()) ||
            (false == usedObjects.insert(action.dwObjID).second))
          return DIERR_INVALIDPARAM;

        const DWORD offset = static_cast<DWORD>(i * sizeof(DWORD));
        objectFormats.push_back({nullptr, offset, action.dwObjID, 0});
        mappedApplicationData[offset] = action.uAppData;
      }

      if (true == objectFormats.empty()) return DI_NOEFFECT;

      DIDATAFORMAT dataFormat = {
          sizeof(dataFormat),
          sizeof(DIOBJECTDATAFORMAT),
          DIDF_ABSAXIS,
          lpdiActionFormat->dwDataSize,
          static_cast<DWORD>(objectFormats.size()),
          objectFormats.data()};

      auto lock = device->GetVirtualController().Lock();

      HRESULT result = device->SetDataFormat(&dataFormat);
      if (FAILED(result)) return result;

      DIPROPDWORD bufferSize = {
          {sizeof(bufferSize), sizeof(DIPROPHEADER), 0, DIPH_DEVICE},
          lpdiActionFormat->dwBufferSize};
      result = device->SetProperty(DIPROP_BUFFERSIZE, &bufferSize.diph);
      if (FAILED(result)) return result;

      if (lpdiActionFormat->lAxisMin < lpdiActionFormat->lAxisMax)
      {
        for (DWORD i = 0; i < lpdiActionFormat->dwNumActions; ++i)
        {
          const auto& action = lpdiActionFormat->rgoAction[i];
          if ((action.guidInstance != deviceInstance.guidInstance) ||
              (0 != (action.dwFlags & (DIA_APPNOMAP | DIA_NORANGE))))
            continue;
          if (0 == (DIDFT_GETTYPE(action.dwObjID) & DIDFT_AXIS)) continue;

          DIPROPRANGE range = {
              {sizeof(range), sizeof(DIPROPHEADER), action.dwObjID, DIPH_BYID},
              lpdiActionFormat->lAxisMin,
              lpdiActionFormat->lAxisMax};
          result = device->SetProperty(DIPROP_RANGE, &range.diph);
          if (FAILED(result)) return result;
        }
      }

      Infra::Message::OutputFormatted(
          Infra::Message::ESeverity::Debug,
          L"SetActionMap: Set a data format for %u mapped action(s).",
          static_cast<unsigned int>(objectFormats.size()));

      applicationData = std::move(mappedApplicationData);
      return DI_OK;
    }
  } // namespace Extensions
} // namespace Xidi
