/***************************************************************************************************
 * Xidi
 *   DirectInput interface for XInput controllers.
 ***************************************************************************************************
 * Fork extension. Kept out of the upstream source files so that upstream changes merge cleanly.
 ***********************************************************************************************//**
 * @file VirtualDirectInputDeviceTest.inl
 *   Unit tests for action mapping on virtual controllers. Included by
 *   VirtualDirectInputDeviceTest.cpp inside its test namespace.
 **************************************************************************************************/

  template <EDirectInputVersion version, bool firefly = false> void NativeActionMapRoundtrip()
  {
    static const Mapper mapper({
      .stickLeftX = std::make_unique<AxisMapper>(EAxis::X),
      .stickLeftY = std::make_unique<AxisMapper>(EAxis::Y),
      .stickRightX = std::make_unique<AxisMapper>(EAxis::RotX),
      .stickRightY = std::make_unique<AxisMapper>(EAxis::RotY),
      .dpadUp = std::make_unique<CompoundMapper>(CompoundMapper::TElementMappers{std::make_unique<PovMapper>(EPovDirection::Up), std::make_unique<ButtonMapper>(EButton::B11)}),
      .dpadDown = std::make_unique<CompoundMapper>(CompoundMapper::TElementMappers{std::make_unique<PovMapper>(EPovDirection::Down), std::make_unique<ButtonMapper>(EButton::B12)}),
      .dpadLeft = std::make_unique<CompoundMapper>(CompoundMapper::TElementMappers{std::make_unique<PovMapper>(EPovDirection::Left), std::make_unique<ButtonMapper>(EButton::B14)}),
      .dpadRight = std::make_unique<CompoundMapper>(CompoundMapper::TElementMappers{std::make_unique<PovMapper>(EPovDirection::Right), std::make_unique<ButtonMapper>(EButton::B15)}),
      .triggerLT = std::make_unique<ButtonMapper>(EButton::B7),
      .triggerRT = std::make_unique<ButtonMapper>(EButton::B8),
      .buttonA = std::make_unique<ButtonMapper>(EButton::B1),
      .buttonB = std::make_unique<ButtonMapper>(EButton::B2),
      .buttonX = std::make_unique<ButtonMapper>(EButton::B3),
      .buttonY = std::make_unique<ButtonMapper>(EButton::B4),
      .buttonLB = std::make_unique<ButtonMapper>(EButton::B5),
      .buttonRB = std::make_unique<ButtonMapper>(EButton::B6),
      .buttonBack = std::make_unique<ButtonMapper>(EButton::B10),
      .buttonStart = std::make_unique<ButtonMapper>(EButton::B9),
      .buttonLS = std::make_unique<ButtonMapper>(EButton::B13),
      .buttonRS = std::make_unique<ButtonMapper>(EButton::B16)});
    MockPhysicalController physical(kTestControllerIdentifier, mapper);
    VirtualDirectInputDevice<version> device(CreateTestVirtualController());
    using Format = typename DirectInputTypes<version>::ActionFormatType;
    using Action = std::remove_reference_t<decltype(std::declval<Format>().rgoAction[0])>;
    constexpr std::pair<UINT_PTR, DWORD> nativeActions[] = {
        {7, 0xff014201},
        {8, 0xff00c201},
        {9, 0xff004203},
        {10, 0xff004204},
        {13, 0xff004400},
        {11, 0xff004401},
        {12, 0xff004402},
        {1, 0xff004403},
        {14, 0xff004404},
        {16, 0xff004405},
        {15, 0xff004406},
        {17, 0xff004407},
        {20, 0xff004408},
        {19, 0xff004409},
        {5, 0xff00440a},
        {6, 0xff00440b},
        {18, 0xff00440c},
        {3, 0xff00440d},
        {4, 0xff00440e},
        {5, 0x81000448},
        {5, 0x810004c8},
        {5, 0x81000411},
        {6, 0x8100044c},
        {6, 0x810004d0},
        {6, 0x8100041f},
        {4, 0x8100044d},
        {4, 0x810004cd},
        {4, 0x81000420},
        {3, 0x8100044b},
        {3, 0x810004cb},
        {3, 0x8100041e},
        {21, 0x81000452},
        {21, 0x8100042a},
        {21, 0x81000436},
        {13, 0x81000416},
        {13, 0x8100041c},
        {13, 0x8100049c},
        {11, 0x81000425},
        {11, 0x81000401},
        {11, 0x81000451},
        {11, 0x8100040e},
        {1, 0x81000426},
        {1, 0x81000405},
        {1, 0x81000450},
        {12, 0x81000424},
        {12, 0x81000403},
        {12, 0x8200040c},
        {16, 0x8100049d},
        {16, 0x8100041d},
        {16, 0x81000406},
        {16, 0x8100044f},
        {17, 0x81000418},
        {17, 0x81000408},
        {17, 0x81000437},
        {14, 0x81000417},
        {14, 0x8100040a},
        {14, 0x8200040d},
        {15, 0x81000432},
        {15, 0x810004b5},
        {18, 0x81000431},
        {18, 0x81000407},
        {19, 0x8100043b},
        {19, 0x8100040b},
        {19, 0x8100044e},
        {19, 0x81000439},
        {20, 0x81000419},
        {20, 0x81000404},
        {20, 0x8100044a},
        {23, 0x81000409},
        {22, 0xff004601}
    };
    std::vector<Action> actions(std::size(nativeActions) + (firefly ? 1 : 0));
    for (size_t i = 0; i < std::size(nativeActions); ++i)
    {
      actions[i].uAppData = nativeActions[i].first;
      actions[i].dwSemantic = nativeActions[i].second;
    }
    if constexpr (firefly)
    {
      actions.back().uAppData = 23;
      actions.back().dwSemantic = DIBUTTON_ANY(15);
    }
    Format format{};
    format.dwSize = sizeof(format);
    format.dwActionSize = sizeof(Action);
    format.dwNumActions = DWORD(actions.size());
    format.rgoAction = actions.data();
    format.dwDataSize = DWORD(actions.size() * sizeof(DWORD));
    format.dwBufferSize = 64;
    format.lAxisMin = -100;
    format.lAxisMax = 100;
    TEST_ASSERT(DI_OK == device.BuildActionMap(&format, nullptr, DIDBAM_DEFAULT));
    for (size_t i = 0; i < actions.size(); ++i)
    {
      TEST_ASSERT(actions[i].dwHow == ((i < 19 || i == 69 || i == 70) ? DIAH_DEFAULT : DIAH_UNMAPPED));
    }
    TEST_ASSERT(DI_OK == device.SetActionMap(&format, nullptr, DIDSAM_NOUSER));
    auto refresh = [&](const SPhysicalState& state)
    {
      device.GetVirtualController().RefreshState(mapper.MapStatePhysicalToVirtual(state, kTestControllerIdentifier));
    };
    const SPhysicalState neutral{.deviceStatus = EPhysicalDeviceStatus::Ok};
    struct Button { EPhysicalButton physical; int trigger; UINT_PTR action; };
    const Button buttons[] = {
      {EPhysicalButton::A, -1, 13}, {EPhysicalButton::B, -1, 11},
      {EPhysicalButton::X, -1, 12}, {EPhysicalButton::Y, -1, 1},
      {EPhysicalButton::LB, -1, 14}, {EPhysicalButton::RB, -1, 16},
      {EPhysicalButton::A, 0, 15}, {EPhysicalButton::A, 1, 17},
      {EPhysicalButton::Start, -1, 20}, {EPhysicalButton::Back, -1, 19},
      {EPhysicalButton::DpadUp, -1, 5}, {EPhysicalButton::DpadDown, -1, 6},
      {EPhysicalButton::LS, -1, 18}, {EPhysicalButton::DpadLeft, -1, 3},
      {EPhysicalButton::DpadRight, -1, 4}, {EPhysicalButton::RS, -1, 23}};
    for (const auto& button : buttons)
    {
      if (!firefly && button.action == 23) continue;
      refresh(neutral);
      DWORD count = INFINITE;
      TEST_ASSERT(SUCCEEDED(device.GetDeviceData(sizeof(DIDEVICEOBJECTDATA), nullptr, &count, 0)));
      auto state = neutral;
      if (button.trigger >= 0) state.trigger[button.trigger] = 255;
      else state.button.set(static_cast<size_t>(button.physical));
      refresh(state);
      DIDEVICEOBJECTDATA events[64]{};
      count = DWORD(std::size(events));
      TEST_ASSERT(DI_OK == device.GetDeviceData(sizeof(events[0]), events, &count, 0));
      bool found = false;
      for (DWORD i = 0; i < count; ++i)
        if (events[i].uAppData == button.action && events[i].dwData == 0x80) found = true;
      TEST_ASSERT(found);
      std::vector<DWORD> packet(actions.size());
      TEST_ASSERT(DI_OK == device.GetDeviceState(DWORD(packet.size() * sizeof(DWORD)), packet.data()));
      for (size_t i = 4; i < actions.size(); ++i)
        if (actions[i].dwHow != DIAH_UNMAPPED && actions[i].uAppData == button.action) TEST_ASSERT(packet[i] == 0x80);
    }
    auto state = neutral;
    state.stick[0] = Controller::kAnalogValueMax;
    refresh(state);
    std::vector<DWORD> packet(actions.size());
    TEST_ASSERT(DI_OK == device.GetDeviceState(DWORD(packet.size() * sizeof(DWORD)), packet.data()));
    TEST_ASSERT(packet[1] == 100);
    DIOBJECTDATAFORMAT object{nullptr, 0, actions[4].dwObjID, 0};
    DIDATAFORMAT raw{sizeof(raw), sizeof(object), DIDF_ABSAXIS, sizeof(DWORD), 1, &object};
    TEST_ASSERT(DI_OK == device.SetDataFormat(&raw));
    refresh(neutral);
    DWORD count = INFINITE;
    device.GetDeviceData(sizeof(DIDEVICEOBJECTDATA), nullptr, &count, 0);
    state = neutral;
    state.button.set(static_cast<size_t>(EPhysicalButton::A));
    refresh(state);
    DIDEVICEOBJECTDATA event{};
    count = 1;
    TEST_ASSERT(DI_OK == device.GetDeviceData(sizeof(event), &event, &count, 0));
    TEST_ASSERT(count == 1 && event.dwData == 0x80 && event.uAppData == 0);
    TEST_ASSERT(DIERR_INVALIDPARAM == device.BuildActionMap(nullptr, nullptr, 0));
    TEST_ASSERT(DIERR_INVALIDPARAM == device.SetActionMap(nullptr, nullptr, 0));
  }
  TEST_CASE(VirtualDirectInputDevice_ActionMap_Native70_ANSI)
  {
    NativeActionMapRoundtrip<EDirectInputVersion::k8A>();
  }
  TEST_CASE(VirtualDirectInputDevice_ActionMap_Native70_Unicode)
  {
    NativeActionMapRoundtrip<EDirectInputVersion::k8W>();
  }

  TEST_CASE(VirtualDirectInputDevice_ActionMap_PovEvents)
  {
    MockPhysicalController physical(kTestControllerIdentifier, kTestMapper);
    VirtualDirectInputDevice<EDirectInputVersion::k8W> device(CreateTestVirtualController());
    DIACTIONW action{};
    action.uAppData = 22;
    action.dwSemantic = DIPOV_ANY_1;
    DIACTIONFORMATW format{};
    format.dwSize = sizeof(format);
    format.dwActionSize = sizeof(action);
    format.dwNumActions = 1;
    format.rgoAction = &action;
    format.dwDataSize = sizeof(DWORD);
    format.dwBufferSize = 16;
    TEST_ASSERT(DI_OK == device.BuildActionMap(&format, nullptr, 0));
    TEST_ASSERT(DI_OK == device.SetActionMap(&format, nullptr, DIDSAM_NOUSER));
    for (bool pressed : {true, false})
    {
      SPhysicalState state{.deviceStatus = EPhysicalDeviceStatus::Ok};
      if (pressed) state.button.set(static_cast<size_t>(EPhysicalButton::DpadUp));
      device.GetVirtualController().RefreshState(kTestMapper.MapStatePhysicalToVirtual(state, kTestControllerIdentifier));
      DIDEVICEOBJECTDATA event{};
      DWORD count = 1;
      TEST_ASSERT(DI_OK == device.GetDeviceData(sizeof(event), &event, &count, 0));
      TEST_ASSERT(count == 1 && event.uAppData == 22 && event.dwData == (pressed ? 0u : 0xffffffffu));
    }
  }

  TEST_CASE(VirtualDirectInputDevice_ActionMap_Native71_ANSI)
  {
    NativeActionMapRoundtrip<EDirectInputVersion::k8A, true>();
  }
  TEST_CASE(VirtualDirectInputDevice_ActionMap_Native71_Unicode)
  {
    NativeActionMapRoundtrip<EDirectInputVersion::k8W, true>();
  }
