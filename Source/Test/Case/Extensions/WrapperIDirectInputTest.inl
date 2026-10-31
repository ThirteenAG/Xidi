/***************************************************************************************************
 * Xidi
 *   DirectInput interface for XInput controllers.
 ***************************************************************************************************
 * Fork extension. Kept out of the upstream source files so that upstream changes merge cleanly.
 ***********************************************************************************************//**
 * @file WrapperIDirectInputTest.inl
 *   Unit tests for IDirectInput8::EnumDevicesBySemantics. Included by
 *   WrapperIDirectInputTest.cpp inside its test namespace.
 **************************************************************************************************/

  struct SemanticTestState
  {
    unsigned calls = 0, virtuals = 0, physicals = 0;
    DWORD previousRemaining = 0;
    bool stop = false;
    std::vector<IDirectInputDevice8W*> retained;
    static BOOL CALLBACK Callback(const DIDEVICEINSTANCEW* info, IDirectInputDevice8W* device,
        DWORD flags, DWORD remaining, void* context)
    {
      auto& state = *static_cast<SemanticTestState*>(context);
      TEST_ASSERT(device != nullptr && (flags & (DIEDBS_MAPPEDPRI1 | DIEDBS_MAPPEDPRI2)));
      if (state.calls) TEST_ASSERT(remaining + 1 == state.previousRemaining);
      state.previousRemaining = remaining;
      ++state.calls;
      if (VirtualControllerIdFromInstanceGuid(info->guidInstance))
      {
        ++state.virtuals;
        DIACTIONW action{};
        action.uAppData = 13;
        action.dwSemantic = DIBUTTON_ANY(0);
        DIACTIONFORMATW format{};
        format.dwSize = sizeof(format);
        format.dwActionSize = sizeof(action);
        format.dwNumActions = 1;
        format.rgoAction = &action;
        format.dwDataSize = 4;
        format.dwBufferSize = 16;
        TEST_ASSERT(DI_OK == device->BuildActionMap(&format, nullptr, 0));
        TEST_ASSERT(DI_OK == device->SetActionMap(&format, nullptr, DIDSAM_NOUSER));
        device->AddRef();
        state.retained.push_back(device);
      }
      else ++state.physicals;
      return state.stop ? DIENUM_STOP : DIENUM_CONTINUE;
    }
    ~SemanticTestState()
    {
      for (auto device : retained) device->Release();
    }
  };
  static void TestSemanticEnumeration(MockDirectInput& native, unsigned physicals, bool stop)
  {
    static const Controller::Mapper mapper({
        .buttonA = std::make_unique<Controller::ButtonMapper>(Controller::EButton::B1)});
    std::vector<std::unique_ptr<MockPhysicalController>> physical;
    for (unsigned i = 0; i < Controller::VirtualController::GetActualCount(); ++i)
      physical.push_back(std::make_unique<MockPhysicalController>(i, mapper));
    auto input = MakeTestWrapperIDirectInput(native);
    DIACTIONW action{};
    action.uAppData = 13;
    action.dwSemantic = DIBUTTON_ANY(0);
    DIACTIONFORMATW format{};
    format.dwSize = sizeof(format);
    format.dwActionSize = sizeof(action);
    format.dwNumActions = 1;
    format.rgoAction = &action;
    format.dwDataSize = 4;
    SemanticTestState state;
    state.stop = stop;
    TEST_ASSERT(DI_OK == input.EnumDevicesBySemantics(nullptr, &format, SemanticTestState::Callback,
        &state, DIEDBSFL_ATTACHEDONLY));
    TEST_ASSERT(state.calls == (stop ? 1 : Controller::VirtualController::GetActualCount() + physicals));
    if (!stop) TEST_ASSERT(state.physicals == physicals && state.previousRemaining == 0);
    for (auto device : state.retained)
    {
      DWORD packet = 0;
      TEST_ASSERT(DI_OK == device->GetDeviceState(sizeof(packet), &packet));
    }
  }
  TEST_CASE(WrapperIDirectInput_Semantics_NoSystem)
  {
    MockDirectInput native;
    TestSemanticEnumeration(native, 0, false);
  }
  TEST_CASE(WrapperIDirectInput_Semantics_HidesPhysicalXInput)
  {
    MockDirectInput native({kXboxOneWirelessXInputController});
    TestSemanticEnumeration(native, 0, false);
  }
  TEST_CASE(WrapperIDirectInput_Semantics_PreservesOtherControllers)
  {
    MockDirectInput native({kLogitechRumblepadNonXInputController});
    TestSemanticEnumeration(native, 1, false);
  }
  TEST_CASE(WrapperIDirectInput_Semantics_Stop)
  {
    MockDirectInput native;
    TestSemanticEnumeration(native, 0, true);
  }

