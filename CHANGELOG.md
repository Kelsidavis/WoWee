# Changelog

## [Unreleased]

### Added
- Localized text resolves its grammar: Korean particles (`|1`), French elision (`|2`), Russian cases (`|3`) and three-form plurals (`|4`). On 3.3.5a the class and race in NPC and quest text come from the game data in the profile's language. With a ruRU profile, character selection offers the case forms of a Cyrillic name before the first login, dialogue and chat use the forms saved on the realm, and addons have `DeclineName` and `GetNumDeclensionSets` (#223)

- The name field at character creation counts letters, not bytes, so Cyrillic names can use all twelve (#223)

### Changed
- **Linux builds are AppImages.** The release workflow, the CI build and `container/run-linux.sh` and `.ps1` now produce one `wowee-<version>-<arch>.AppImage` instead of the `.tar.gz` release archive, the `.deb` CI artifact and the loose `build/linux` tree. It carries its libraries; the Vulkan loader and driver come from the system. `asset_extract` and the asset manager run from it as `--asset-extract` and `--asset-manager`. The container build keeps its CMake build tree in a Docker volume and rebuilds an existing builder image once, since it has no revision label. `container/appimage/build-appimage.sh` makes an AppImage from any build tree

- The AppImage carries this project's `LICENSE` and `NOTICE` and SDL3's licence under `usr/share/doc`; the builder image installs SDL3 from Ubuntu's packages, so linuxdeploy finds its licence through dpkg. The build hides linuxdeploy's "Could not find copyright files" warnings for the client, its tools and the icon, which no package owns and whose licence is the project's own; any other warning stays

- **The Linux builds moved to Ubuntu 26.04 and its SDL3.** The container image and the Linux jobs of the build, release and security workflows run on Ubuntu 26.04 and install SDL3 3.4 as `libsdl3-dev`, where they built SDL 3.2.24 from source. The AppImages, the release ones included, now need glibc 2.43 or newer (Ubuntu 26.04, Fedora 44 and later). Ubuntu's SDL3 links the X11, Wayland and audio libraries it uses where the one built here loaded those it found, so the AppImage carries some of them (libdecor, libpulse, libxkbcommon, the X11 extensions) and needs the rest from the system: libX11, libwayland-client, libasound, libdrm, libgbm and libfribidi, which desktops have. Its launcher points the libdecor it carries to the system's plugins on Fedora, openSUSE and Arch, so windows keep their title bar under GNOME on Wayland

- The Linux container build needs no network access, and its image has no git, curl or CA bundle. linuxdeploy, appimagetool and the AppImage runtime come with the image at pinned versions checked against their SHA-256 hashes (the runtime of the CI and release AppImages, which appimagetool downloaded unchecked, is now pinned as well), and an empty `mesa-libgallium` package stands in for the shared core of the Mesa drivers and the LLVM it brings, some 210 MB that SDL3's dependency on libgbm would otherwise add and that no build loads. A build tree that an image with another distribution or compiler left in the volume is started over

- The container builds no longer fetch or copy the FidelityFX SDKs: the AMD backends are off by default and none of the builds turns them on. `WOWEE_FFX_SDK_REPO` and `WOWEE_FFX_SDK_REF` now apply only to `build.sh`, `rebuild.sh` and their PowerShell twins. An existing macOS or Windows image still fetches them until it is rebuilt once with `--rebuild-image` (`-RebuildImage`)

- Cloning with submodules, `git submodule update` and the CI checkouts no longer fetch `extern/FidelityFX-FSR2`, about 43 MB of mostly Windows tools and sample media, and with `--recursive` AMD's Cauldron framework and its media as well. Like `extern/FidelityFX-SDK`, it is marked `update = none`; the build scripts still fetch it when it is missing

- The Linux container build no longer compiles the unit tests (`-DWOWEE_BUILD_TESTS=OFF`): nothing in it ran them, and they were about 900 of the 1,490 build steps. CI still builds and runs them

- The AppImage prints a clear message, with the package to install for Debian, Ubuntu, Fedora and Arch, when the Vulkan loader (`libvulkan.so.1`) is missing, in place of the dynamic linker's "error while loading shared libraries"

- `WOWEE_GPU` selects the Vulkan device by its `vendor:device` ID, as the log prints it (`WOWEE_GPU=10de:2486`); a device pasted whole from the log is read by its ID. It takes IDs only, not names, and every log line about it says so. `0`, `off`, `false` and `no` leave the choice to the client. It is also how to keep the client on an integrated GPU: the order the system lists the devices in, which the Windows graphics settings, `DRI_PRIME` and `MESA_VK_DEVICE_SELECT` set, now decides only between devices the client ranks the same. The startup log lists the usable devices (`Available Vulkan devices:`, at info level) and names the one in use as `Selected Vulkan device: name (vendor:device)`, which replaces `Vulkan device: name vendor=0x... device=0x...`. If Vulkan start-up then fails on that device, the log names it, the step that failed and, where the step reports one, the Vulkan error, and gives the `WOWEE_GPU` value that tries another device

- A device that reports a Vulkan version below 1.3 always keeps the shadow pass on its render pass. Where its driver offered dynamic rendering as an extension, the client called the Vulkan 1.3 entry points without having enabled it

### Fixed
- Leg armour with armoured thighs is drawn, on the player, on others and in previews. Ymirjar Lord's Legguards and some two hundred other pieces left the thighs out, and NPCs wore every kind of leg piece at once (#274)

- General, Trade, LocalDefense and LookingForGroup are the realm's own channels, so other players' messages and names appear in them. They were asked for without the zone or the channel's id, which some realms refuse and others answer with an empty custom channel. Trade is joined in cities and keeps its number outside them, and the zone's channels follow the player on realms that leave that to the client (#290)

- A custom channel joined from the chat panel or with `/join` is added to the chat window instead of being reported as an invalid name

- A mount on the action bar goes grey where it cannot be used: indoors, and for a flying one where flight is not allowed. Trying anyway says "You can't use that here." (#275)

- The achievement panel counts what can be earned, as the original does: 1058, without the other faction's, the statistics or the Feats of Strength. Dates on realms that wrote 2025 as 121 are right, statistics that add up several counters show their value, and the Statistics tab opens on its summary (#277)

- Factions moved to inactive are listed under an Inactive heading (#278)

- Companions learned from later summoning spells, such as the Argent Squire and the Ethereal Soul-Trader, are on the companion tab. The first companion is selected and shown when the tab opens (#279)

- The character sheet has its Currency tab, with honor and arena points, badges and emblems, and currencies can be watched on the backpack. The skills tab shows talent lines without a rank and no longer lists Mounts and Companions (#280)

- The talent window has no pet tab without a pet, shows the icon of each specialization's main tree, and greys out what cannot be learned (#283)

- Glyph sockets show the glyph's rune, and each is major or minor and opens at the level it does in the original (#284)

- The spellbook keeps professions, racials and weapon skills in General, leaves out recipes, languages, mounts and companions, and shows each spell's rank (#285)

- The quest log shows a quest's type, suggested group size and daily mark, sorts by level, and lists the reputation a quest asks for. The rewards, time left and Share button belong to the quest selected; with more than one zone in the log they could be another's (#286)

- The channel list groups channels under World and Custom, which can be closed, and members are named once the realm has answered (#287)

- The PvP window shows today's, yesterday's and lifetime honorable kills and honor, and the arena teams while a season is on (#288)

- Text is drawn over the art of its own layer. The titles of the PvP window and the companion tab were hidden behind their backgrounds (#279, #288)

- Random Battleground is at the top of the battleground list, followed by one with a Call to Arms, and the rewards shown are the realm's own (#289)

- On TBC realms, money, rested experience, honor, arena points and the explored parts of the map are read from the right place

- Logging back in on a mount no longer crashes TrinityCore realms older than January 2027. The client confirmed the rider's height before it had named the character it moves (#276)

- Turning the minimap with the camera puts what lies ahead at the top. The map was turned a quarter too far and its markers the other way, so neither matched the ground nor the player's arrow (#266)

- A square minimap has a square border, and markers and the mouse reach its corners. The round one was still drawn over it (#265)

- Ticking "Equipment manager" shows its button on the character sheet at once, where it took until the next login (#268)

- Rooms in Dalaran, Stormwind and other buildings that keep their ambient light apart from their lamps are as bright as in the original client, and the sun's shadow no longer darkens the inside of any building (#241)

- The Taming Rod and other items with no price and no slot start their spell and name no races they are not limited to. Their data was read one field too far along (#270)

- A failed tame says the reason the server gave: every one was named as another, and those past the seventh as unknown (#271)

- **A shut door stays shut and stops the player.** A door that shut itself was drawn open again, and holding the key led through every shut door that is an M2 model. Doors now stop the player at their surface, and let them through when open or blown open. Doors also take their open and shut pose where the model has no animation leading to it, and TBC reads the state of game objects from its own field

- Shut cells, curtains and portals made of a single sheet stop the player from both sides, nobody jumps through a shut cage or pillar too tall to jump over, and a trap that stays in view springs every time

- Tables, crates, pillars and the other objects of the world stop the player where the game gives them a collision mesh. Outdoors they only slowed the player down, and inside buildings nothing stopped the player at all (#257)

- The player's character fades out as a wall pushes the camera into it, where its head and helmet were shown from the inside (#256)

- Items in the guild bank show their icons as soon as the client knows them, where they stayed question marks until the tab was opened again (#251)

- A right-click takes an item out of the guild bank, where the server answered "Internal bag error". Part of a stack dropped on the backpack takes that many and goes to the slot it was dropped on (#252)

- The guild bank's logs name who did what, start with the newest entry and scroll. A log with an item the client did not know yet stopped there, and a bought tab stopped the money log (#253)

- Guild bank tabs show their icons, and choosing a new one saves it (#254)

- The Who window shows the zone each player is in (#262)

- Holding an arrow in the character window turns the character, and holding a chat scroll button keeps scrolling (#258)

- A window with a saved resolution close to the display's size opens on the screen, where it ran off the right and bottom edges (#260)

- The Windows installer carries the client's version, where it always said 1.0.0 (#261)

- Item tooltips show the gems in the sockets and light up a socket bonus that is met, and a gem's own tooltip says what it gives. Ratings and powers read as the game's "Equip:" lines, and resilience is no longer called spell power (#259)

- Guild bank tabs after the first show their items on TrinityCore and AzerothCore, where opening one also lost the names of the tabs. A tab keeps its items when another member moves one, and the view stays on the tab chosen

- The guild bank shows what the member's rank may do with each tab and what is left to take today, in stacks and in gold

- Items can be moved within the guild bank

- Bankers, innkeepers and other NPCs answer a right-click on TrinityCore when they have no conversation of their own. The client greeted every NPC the same way, and that server answers a greeting only from those that have one (#255)

- A character falling past a gap lands on the floors further down, where it could drop through them once the client had seen the ground below

- Walking or riding off a high edge of a building falls, or flies on with a flying mount, where the character sank to the floor below at a steady pace. A mount flying level over such an edge is no longer set down (#239)

- A character teleported to another continent off a ship can move there. The client kept them still until the ship appeared, which it never did (#248)

- On TrinityCore a character moves again after the server takes control away and gives it back, as fear and mind control do. The client now names the character it moves each time, where the server dropped its movement until the next login (#248)

- The glow around Outland and Azeroth on the cosmic map lies on their frames (#249)

- The interface's map and its dropdowns follow the map when it is moved by clicking or zooming, where the names of the previous zone showed through (#249)

- Party members, quests, rares, the corpse and the spirit healer are shown only on the continent they are on, and party members only on their own map's minimap (#249)

- Azuremyst Isle and Bloodmyst Isle are at their place on the map of Kalimdor, and the blood elf zones at theirs on the Eastern Kingdoms, with their names, flight points and the player (#249)

- Account-bound items say "Binds to account", where those without a slot were called "Consumable" (#250)

- "Unique-Equipped" is shown on the items that are, where it followed the flag for a quest item's glow (#250)

- Things behind a wall, a floor or a ceiling of a building can no longer be pointed at, selected or used through it (#247)

- The world map opens on the current zone in Eversong Woods, Ghostlands, Silvermoon City and on the Isle of Quel'Danas, where it opened on the world or on Outland (#244)

- Closing the window logs the character out first. In an inn or a city they leave the world at once; elsewhere, or if the server does not answer within a second, the window closes as before (#243)

- The chat messages for screenshots and recordings show the home folder as `~`, as the log does, and with it no account name (#242)

- The raid groups no longer stand on the screen after joining a raid. They are part of the raid panel again and open and close with it (#240)

- A flying mount that lands somewhere high flies on when it rides off the edge, where it fell with its wings folded until space was pressed (#239)

- NPCs that ride a mount are drawn on it, as other players are, on every expansion. The mount follows its rider, walks, runs or flies with them and goes when they dismount (#235)

- Flying creatures fly. The drakes around Wyrmrest Temple stood on the air with folded wings; the client now reads the flight mark on a creature's path, levitation, hover and, on WotLK, the server's animation tier, and uses the flying stand, walk and run of models that have them (#230)

- WotLK creatures walk the paths the server marks as walked, where they ran along them at walking speed (#231)

- Entering the world inside a building puts the character on its floor. After switching characters or a long teleport they could end up on the ground under it (#233)

- A flying mount no longer passes up through the floors and ceilings of buildings (#229)

- Portals and glows that are creatures turn to face the camera, where they stood still and went thin from the side (#226)

- Creatures and mounts draw their second texture, reflections, scrolling textures and tint. The Celestial Steed is a glowing blue instead of dark (#236)

- Models with one opacity for all their animations use it in all of them. Past the first they were drawn solid

- Logging out returns to character selection, on the same connection, where it went to the login screen (#227)

- The extra action bars appear when they are turned on, the bottom right one included, and Action bar scale resizes the bars. Settings > Action Bars can also keep their empty slots visible. The sliders that moved bars this client no longer draws are gone (#232)

- In a window narrower than 4:3 the interface shrinks to fit the width, so the ends of the main action bar stay on screen (#232)

- Guild rosters over 1000 members are read whole. The list stopped at 1000, and members after that were missing from it and from the online count. Offline members show the zone they logged out in (#225)

- A flying mount still flies after logging out and back in, and a character that logged out in the air comes back in the air. Slow fall, water walking and hover are kept as well (#228)

- Buttons draw their text in the font, colour and alignment the interface declares for them. Most drew it in the default font, white and centred, gossip options among them. Innkeeper and spirit healer options show their icon (#234)

- Other players stay in the saddle while their mount moves, where they sank through it, and sit at the height the mount's model gives (#237)

- Party members show their name instead of "Unknown" (#238), and a party no longer stays on screen after switching to a character that is not in it

- Characters with more than 1024 spells have all of them. The rest were read as cooldowns

- Packets over 32 KB from a 3.3.5a server no longer drop the connection. The server marks them with a third size byte, which the client did not read; it logged `World packet framing desync: oversized packet` and disconnected (#224)

- The Warden warnings in the log say when hash requests go unanswered because `WOWEE_WARDEN_ANSWER_HASH=0` is set. They named only a missing `.cr` file. The `packetsAfterGate` count, which was always 0, is gone from the log (#224)

- Assets built into a folder other than the default are found after a restart. The asset builder offered the choice and recorded it nowhere, so the client went on looking in the per-user folder. The builder and `extract_assets.ps1` now record the folder in `data_location.txt` beside the per-user `Data` folder

- A `WOW_DATA_PATH` that holds no extraction no longer hides one the client can find elsewhere; the log says which folder it used

- Windows builds by the documented CMake commands link `Data` beside the client. Only `build.ps1` did, and without it the client had no expansion profiles and opened no assets. The client also changes into its own directory at startup on Windows, as on Linux and macOS

- The client prefers a discrete GPU over an integrated one when a machine has both. vk-bootstrap's `prefer_gpu_device_type` ranks nothing unless `allow_any_gpu_device_type(false)` is also set, so the loader's first device won: the integrated GPU, on a hybrid-graphics laptop. The client now ranks the devices itself: any GPU before Vulkan on the CPU (lavapipe, SwiftShader), then a device that reports Vulkan 1.3 before one that does not, then a discrete GPU before any other. That also ends lavapipe at 1.3 winning over a GPU whose driver stops at 1.2. A device that can present but not draw is no longer chosen

- The client asks for the `VK_AMD_device_coherent_memory` feature only where the device has it. Mesa before 25.3 also lists the extension for AMD GPUs older than Vega (GFX6 to GFX8), which lack the feature, and asking for it there makes creating the device fail

- The client reports the error and exits, or on a resize tries again, when the driver cannot give it the images of the swapchain; it used to go on with an invalid result and crash

- AppImage packaging stops immediately when downloading or verifying a packaging tool fails. Addon saved variables now live under the user's config directory instead of beside addon code, so bundled addons retain their settings in the read-only AppImage. Existing settings beside addons are read until saved in the new location.

- The Linux container build failed certificate verification on its `git clone` of SDL3 and of the FidelityFX SDKs: `git` was installed without its recommended packages, the CA bundle among them. It clones nothing now

- **Container builds reported their version as "unknown".** The copy of the tree they build has no `.git`, and the Linux image no git, so the `run-*` scripts now work out what the version is made from with the host's git (`container/git-describe.sh` and `.ps1`) and pass it in

- A build that is not a release named only the last one, on the login screen, in the settings and under About WoWee. It now shows its commit and branch instead, and says when the tree had uncommitted changes: `4ea3aba8 on master with uncommitted changes (built 2026-12-13)`. The compiled shaders, which a build rewrites in the source tree, do not count as changes, so they no longer put `-dirty` into the name of a CI AppImage either. Nor do line endings, which Git for Windows checks out as CRLF: MSYS2's git, which CMake finds in the Windows builds, would otherwise call every text file changed

- The editor builds with GCC 15, as on Ubuntu 26.04, which stopped at two of its warnings under `-Werror`. A water layer read from a terrain JSON file kept an uninitialised flags field, now 0; and the one-tile map of `--gen-world-map-arena` tripped a false `-Wstringop-overflow`

- `run-macos.ps1` and `run-windows.ps1` did not build their image on the first run: they took the `[]` that `docker image inspect` prints when there is no image for one. Under Windows PowerShell 5.1 they and `run-linux.ps1` stopped at that check instead, at docker's "No such image" on stderr

- **A Linux container build could contain another checkout's code.** All checkouts shared the Docker volume `wowee-linux-build` and are built at the same path in the container, so ninja took objects compiled from one worktree for up to date in the next. Each checkout now has its own volume, whose name `run-linux.sh` and `.ps1` print; the old one can go: `docker volume rm wowee-linux-build`

- The container builds could not start from a checkout with Git for Windows' default CRLF line endings, which Linux takes for part of the interpreter's name. `.gitattributes` now keeps the shell scripts and `container/` at LF; in an existing clone, delete those files and restore them with `git checkout`

- A build without a tag behind it, whose version is a bare commit, could announce an older release as an update: the check compared the digits the commit starts with. It is now skipped, as for an unknown version

- The Linux builder image installs `glslc`, the only shader compiler CMake uses. Without it no shader was compiled, the build fell back to the committed `.spv` files, and the eight shaders that had none (grass, HiZ and M2 culling, world-map fog, editor water) were missing from the AppImage

- `asset_extract` and the asset manager open the game's MPQ archives read-only. Without `MPQ_OPEN_READ_ONLY` StormLib asks for write access too, which neither tool needs, so archives on a read-only mount, in another account's install, or marked read-only failed to open

- `asset_extract` replaces the `WoW.exe` and DLLs it cached from a read-only install. The copies kept the read-only mode, so the next extraction could not overwrite them and Warden checks went on using the old files

### Documentation
- The README no longer lists packages per Linux distribution, since a Linux build needs none; the build guide keeps them for native development builds and gains the Fedora list

- The README no longer says that only debug builds carry the soundtrack: every build tree does, the packages leave it out, and the music is not under the MIT licence. The comment above the install rule in `CMakeLists.txt` said the same

## [v3.1.54] - 2026-10-24

### Fixed
- **The TBC chat window showed no messages.** Pre-3.0 interfaces read event arguments from the `arg1`..`argN` globals, and only `arg1`..`arg9` were set. TBC's ChatFrame reads `arg11` for the player link, so every chat line raised an error. Handler globals now run to `arg20` on Classic, Turtle and TBC

## [v3.1.53] - 2026-10-24

### Fixed
- **TBC logins on CMaNGOS realms stopped at the character list.** CMaNGOS holds the character list until Warden reads the client's system information, and the 2.4.3 Warden module, `g_theGxDevicePtr`, `CWorld::enables` and last-input addresses were left unset. They now point at the emulated runtime data, and the 3.3.5a Warden module address is set for CMaNGOS WotLK. Addresses come from CMaNGOS's scripted scans; live realm testing remains required
- **Open-lock spells follow the 3.3.5a client's skill rule.** A known spell is cast only when its minimum points reach the lock's Skill, or 5 x the object's level when the lock has none. Classic and TBC keep the previous behavior
- **Gameobject use range is measured against the display box on WotLK.** The box is scaled, rotated and extended by 5 yards, so large objects can be used along their full length and small ones require a closer approach. Fishing nodes reach 100 yards and spell focuses use a sphere. Classic and TBC keep the 10-yard sphere

### Documentation
- The README and quickstart advise limiting build jobs, for example `-j2`, on machines that run out of memory

## [v3.1.52] - 2026-10-22

### Added
- **Classic and TBC Warden memory checks are graded offline.** Build 5875 fixtures cover 74 CMaNGOS and 80 vmangos checks; build 8606 fixtures cover 61 CMaNGOS TBC checks. All pass against the supplied 1.12.1 and 2.4.3 executables with three request keys. Set `WOWEE_TEST_CLASSIC_WOW_EXE` and `WOWEE_TEST_TBC_WOW_EXE` to run them. Scripted scans and live realm compatibility remain unverified
- **Android uses a foreground service to keep the session alive in the background.** Device testing remains required

### Changed
- **Android starts FrameXML at the largest supported UI Scale.** Saved player settings still take precedence
- **Warden code scans reuse HMAC setup across the search**, reducing repeated work

### Fixed
- **Classic Warden memory reads initialize the nameplate and follow distance limits.** Build 5875 checks now receive runtime defaults instead of zero-filled file values
- **The shadows toggle is available again.** Disabling it stops shadow sampling while retaining the shadow pass; live GPU validation remains required
- **AzerothCore code-scan grading checks the executable build**, so a Classic or TBC executable cannot be mistaken for the required build 12340

### Documentation
- Updated the README's interface and Warden descriptions and removed the Orgrimmar screenshot

## [v3.1.51] - 2026-10-22

### Added
- **Warden answers AzerothCore and TrinityCore realms in full.** The 3.3.5a hash request is answered without a `.cr` file - from a built-in table for the module those servers send, or by any other module itself, run in the emulator - and the cheat checks that follow are answered as a genuine client answers them. `WOWEE_WARDEN_ANSWER_HASH=0` leaves the hash request unanswered, as before, and the server then sends no checks
- **Warden check answers are graded against AzerothCore's own check list.** `test_warden_check_grader` lays the server's checks out as it sends them and grades the reply by its rules; the memory checks run when `WOWEE_TEST_WOW_EXE` names a build 12340 `WoW.exe`

### Changed
- **The cooldown tracker and damage meter are interface panels.** The meter keeps counting once the combat log is full
- **The level-up and resurrection banners are interface frames**
- **The Classic combat log goes to the 1.12 Combat Log tab as chat.** TBC's combat log events use TBC's layout, and 1.12 fonts have fallbacks
- **The asset panel, its folder browser and the asset tool's window use the paper controls**
- **Warden check rounds no longer fill the log with warnings.** A round is summarized at info level and each check is at debug level; warnings are left for a memory read that missed, an unknown check, or a `WoW.exe` of the wrong build

### Fixed
- **Warden memory checks were read from whichever `WoW.exe` was found first.** Each expansion's executable is read from its own `Data/expansions/<id>/misc`, one of the realm's build is preferred, and one of another build is named in the log. The 3.3.5a login state reads as it does in a running client
- **Warden scans that found nothing were answered `0x00`.** TrinityCore and AzerothCore pass only `0xE9`, which vmangos and CMaNGOS also take as clean
- **Genuine Blizzard Warden modules failed their signature check.** The signature and key are read little-endian, and the `NGIS` tag is left out of the signed data
- **The Warden module could not run in the emulator.** Its entry point, exports and client services are thiscall, each Windows import pops its own arguments, and every call is bounded
- **The PvP window re-centred itself on every 1.12 login**

### Removed
- **The native settings window, its chat tab and the chat background and fade settings.** The game menu and its options frames are the interface's on every expansion
- **The native zone banner, and the zone, area trigger, discovery and quest complete toasts.** `ZoneTextFrame` is the only banner
- **The reputation, honor, loot, quest progress, whisper and nearby level-up toasts.** Chat carries each message
- **The native Classic combat log window, and the player info and entity list debug windows**

## [v3.1.50] - 2026-10-22

### Changed
- **The pet talent reset and the duel countdown are interface frames.** The reset is a popup raised from `CONFIRM_PET_UNLEARN` with `ConfirmPetUnlearn` and `CancelPetUnlearn`; the countdown counts "3, 2, 1, Fight!" in the middle of the screen

### Removed
- **The instance lockouts and equipment set windows.** Nothing could open them; the interface's raid info and gear manager are the ones in use

## [v3.1.49] - 2026-10-21

### Added
- **Item tooltips show restrictions.** `Classes:`, `Races:`, `Requires <faction> - <standing>` and `Socket Bonus:` lines

### Fixed
- **The Combat Log tab was empty.** Combat events reach it as `COMBAT_LOG_EVENT` in the layout the addon parses, and it keeps its history for a refilter. `/combatlog` selects the tab
- **Windows: the update check failed with `certificate verify failed`.** TLS verification trusts the Windows root certificate store
- **Android: the interface drew under display cutouts and rounded corners.** FrameXML and the movement stick stay inside the safe area, and the interface rescales when the window changes size or the device is folded
- **Warden memory checks failed on phones.** The Android data subset carries the cached `WoW.exe` and its DLLs. The extractor and the client find them whatever their case, and a missing `.cr` file says what it means

### Removed
- **The native skills, combat log and threat windows, and `/threat`.** Skills are the character sheet's tab and threat reaches addons through `UnitDetailedThreatSituation`

## [v3.1.48] - 2026-10-20

### Added
- **Command-based key bindings.** Gameplay, the interface and gamepad buttons share one binding system, with two keys per command and rebindable controller buttons. Autorun keeps `` ` `` and NumLock, existing saved bindings keep the new defaults, and Ctrl-walk and the camera reset are rebindable (#198)

### Fixed
- **Android: tapping an NPC only targeted it.** A second tap on the targeted unit talks to it, loots it or attacks it, as a right-click does
- **Chests on AzerothCore gave no quest credit.** Clicks on a gameobject wait for its query, the lock is read on every expansion, and every use is reported (#196)
- **A new character logged a quest resync timeout.** An empty quest log is taken as empty; a quest marker that is not drawn now logs why (#199)

## [v3.1.47] - 2026-10-16

### Fixed
- **Chinese, Japanese and Korean names drew as `???`.** A CJK font is merged under every interface font: the localized client's own if the data has one, otherwise the system's, with a Korean face added on macOS and Windows (#157)
- **The client failed to build against OpenSSL 4.** Hostname verification uses the `X509_VERIFY_PARAM` calls rather than the deprecated `SSL_set1_host` (#195)

## [v3.1.46] - 2026-10-15

### Added
- **Mouse buttons 4 and 5.** Side buttons can be bound as keys and reach the interface as `Button4` and `Button5` (#194)

### Fixed
- **Dodges, parries and evades on WotLK melee hits showed nothing.** Melee hits are read in WotLK's layout and victim states with the servers' numbers; partial blocks show the blocked amount (#182)
- **A second press of a queued swing ability unlit the first.** Only the refusal of the press that queued it clears it, and no press goes out with cast count 0 (#183)
- **The pet menu offered Rename after the pet was named.** `PetCanBeRenamed` reads the pet's rename flag (#184)
- **Spell misses showed the wrong result.** Miss types use the servers' numbering, and the spell miss log reads whole guids (#185)
- **Combat log filters asked the wrong question.** `bit.band`, `bor` and `bxor` take any number of arguments (#186)
- **Quest kill progress went to chat.** It is shown in the middle of the screen, with quest objects named from the object cache (#187)
- **Dispels were attributed backwards.** The dispel, spellsteal, instakill and dispel-failed logs are read as the servers write them (#188)
- **Interrupts, drains, burns and pet feeding showed nothing.** The spell execute log is read with the servers' effect numbers (#189)
- **Recipes using CREATE_ITEM_2 had no created item.** It is effect 157, not 114 (#190)
- **TBC energize, cast failure and cast delay logs were misread.** Their guids are packed (#191, #192)
- **Classic item pushes were dropped.** Classic's item push result has no carried count (#193)

## [v3.1.45] - 2026-10-14

### Fixed
- **Auto Shot read as repeating when it was not.** It repeats from the moment the press is sent until it is refused or cancelled, and another hunter stopping their shot no longer stops yours (#164)
- **Action bar cooldowns were not drawn.** Buttons show the cooldown and global cooldown sweep, light up while their spell is being cast, and an on-next-swing ability stays lit until the swing (#160)
- **The pet menu never offered Abandon.** `PetCanBeAbandoned` reads whether the pet is a tamed hunter pet (#178)
- **Fog, sandstorms and thunderstorms were drawn as rain.** Weather is read as the server's weather states, and all weather packets post the chat line and addon event (#180)
- **Feign Death was treated as dying.** The player stays alive while feigning, and a death during the feign still counts (#181)

## [v3.1.44] - 2026-10-14

### Fixed
- **Tab skipped neutral mobs.** Tab and TargetNearestEnemy now pick hostile and neutral units alike, and skip friendly units, critters, and units the server marks unselectable, unattackable or immune to players (#161)
- **Escape went straight to the game menu with a target selected.** It clears the target first, as the stock interface expects (#162)
- **Key bindings marked to run on key release ran only on the press.** They now run their release half too (#163)
- **Neutral units read as friend or enemy.** They are now neither, and `UnitReaction` answers for players as well as creatures, in either argument order (#165)
- **The game clock stood still between server time packets.** It now advances at the server's speed and wraps at midnight (#166)
- **Saved key bindings were not loaded until the bindings panel opened.** They load at startup, including a binding saved only in the second slot, and Default resets to the client's real defaults (#167)
- **AFK, DND and `UnitPlayerControlled` read the wrong flag bits** (#168)
- **/who asked only for players near your own level.** It asks for every level (#169)
- **The resting state came from the rest XP byte and a misread quest packet.** It comes from the player flags only, and resets when switching characters (#170)
- **Party frames stayed empty.** `GetPartyMember` reports filled slots, and raid party units resolve within your own subgroup (#171)
- **WotLK shapeshift forms were read from the wrong field**, including on login while shapeshifted (#172)
- **Spells that cost a percentage of base mana showed no cost** and were not checked against the right power type (#173)
- **Taxi flights were detected with the wrong unit flag** (#174)
- **Other players' vehicles were treated as your own** (#175)
- **Minimap pings from other players had the wrong sender on WotLK** (#176)
- **`/console` did nothing.** It sets console variables (#177)

### Tests
- A test harness that feeds server packets through the game handler (#179)

### Build
- The FidelityFX SDKs are fetched at their recorded submodule commits
- CI retries stapling on transient network errors

### Docs
- Building StormLib from source on Arch (#158)

## [v3.1.43] - 2026-10-13

### Fixed
- **Terrain did not blend and the minimap was black on some NVIDIA drivers.** Textures were uploaded with host image copy in formats the driver cannot take it for, such as the terrain's alpha maps, and every one failed to create. Host image copy is now used only where the format supports it, and anything else takes the staging path. `WOWEE_VK_NO_HOST_IMAGE_COPY=1` turns it off entirely (#155)
- **Candelabra flames drew as large squares and the candelabra itself looked washed out.** A light fixture with a flame on each candle was taken for a spell effect (#156)
- **Fireball and other spell missiles were invisible.** Missiles now fly from the caster to the target at the spell's speed, and the impact effect plays where they land (#156)
- **Render pass mismatches with anti-aliasing off.** The scene continuation and water reflection passes no longer differ from the scene pass they have to match
- **GPU markers inside the scene pass.** Checkpoints and timestamps were recorded where only secondary command buffers are allowed. They are recorded outside it now. The multithreaded path no longer breaks the world down pass by pass on the GPU timeline; `WOWEE_SINGLE_THREAD_RECORD` still does

### Diagnostics
- `WOWEE_PREVIEW_MSAA=1|2|4|8` sets the character preview's sample count, for the NVIDIA device loss at character select (#154, #157)
- A texture that fails to create logs its format, usage and the driver's error code

### Build
- CI actions moved to their current major versions, off the deprecated Node.js 20 runtime

## [v3.1.42] - 2026-10-03

### Fixed
- **Shared scene attachments are synchronized before reuse.** The swapchain framebuffers share their depth, multisample and depth-resolve images, and the next frame could start writing them before the last had finished (#154)

## [v3.1.41] - 2026-09-30

### Build
- **The v3.1.40 build failed its interface sweep.** The battleground-join handler's pending-join marker, which only this client's unanswered-join timeout reads, was reported as state the interface was never told about. It is recorded as client bookkeeping, and the sweep passes
- A newer push to a branch cancels the older Build and Security runs still going on it

## [v3.1.40] - 2026-09-30

### Added
- **Boats ride the water.** Rowboats, canoes and punts moored in a canal or on a lake rise, fall and rock gently, each in its own time. A boat pulled up on a beach stays still

### Fixed
- **No prompt when a battleground queue popped.** The interface was told which state the queue was in where it expected which queue it was, so the "enter battleground" prompt was raised for the wrong queue or not at all. The prompt appears now
- **Leave Queue did nothing.** It looked for an invitation to decline, and a queue still waiting has none. It leaves the queue picked, popped or not
- **A refused battleground queue said "Your group has joined the battleground."** The server's answer was read as success whatever it said. The reason is shown now - Deserter, too many queues, and the rest - and a join the server leaves unanswered, such as a random battleground on a realm that keeps it back, says so after five seconds
- **Time in queue read "13 |4Sec:Sec;" and stood still.** The interface's plural escape is resolved now, and the time counts up between the server's once-a-minute updates
- **Duels could not be accepted or declined.** Both answers went out without the duel flag the server reads first, and it dropped them. The challenger was also read from the wrong field and named as a number, and the player issuing a challenge was asked to accept it
- **Tooltips with line breaks ran out of their box.** Lines joined with `|n`, such as the Wintergrasp timer's, were measured as one line
- **The PvP and battlemaster windows** open in the middle of the screen and can be dragged, as can the battleground scoreboard
- **The camera went under the ground** after a taxi flight and on sharp rises. Terrain more than half a yard above the camera was taken for a ceiling and ignored. The camera stays above the ground outdoors, is kept clear of it on a flight, and is held clear of the ground beside it as well as below
- **Azshara's trees were see-through.** A tree carrying falling-leaf emitters was taken for a spell effect and drawn additively
- **Waterfalls paused, or froze after one pass.** The water's scroll was tied to an animation clock that looped at a fixed 3.3 seconds, or never, instead of at the scroll's own length. Stranglethorn's waterfall was also treated as a plant, for the "thorn" in its name
- **Parts of Stormwind, and many other buildings, were very dark.** Light baked into a building's outer walls was used to darken them, and most of it is near black. It adds to the light now
- **Sunlight lit the mist through mountains.** A ridge far off on the sun's side was not drawn into the shadow map, so it cast no shadow on the air or the ground near the player
- **Water reflections jittered while the camera moved.** The reflection was sampled through the camera of the next frame
- **Hyjal's world map showed a neighbouring zone, or nothing.** A zone with no map of its own opens its continent, as the original client does
- **Cloaks, sheathed weapons and the no-cloak back.** Each cloak uses its own length, one-handed weapons sheathe at the hip and shields on the back, each arm reaches for the right weapon, and the back without a cloak is drawn with the torso's clothing and lighting (#150, #151, #152, thanks @banishlight)

### Changed
- **Canal water** is less see-through and shows more of its own colour, however shallow

## [v3.1.39] - 2026-09-24

### Fixed
- **Kicked from the server a few seconds after entering the world.** Some Warden answers are built off the main thread, and nothing sent them once they were ready, so the server's check went unanswered and it dropped the connection. They are sent now, and one still being built when the connection ends is dropped rather than sent on the next (#146)
- **Loot buttons took the wrong item, or nothing.** Taking an item removed it from the list, so every item after it moved up a slot under buttons that kept their old numbers. Taking the money did the same to every item. Taken items and money now keep their slots (#148, thanks @banishlight)
- **"StormLib not found" with StormLib installed.** `extract_assets.sh` looked for a library named stormlib, but StormLib's file is `libstorm`, and a source build lands where Fedora's loader does not look. The script finds both now

### Changed
- **Fedora and Nobara StormLib steps.** StormLib is not packaged for either, and the README now gives the source build, installed under `/usr`

## [v3.1.38] - 2026-09-23

### Added
- **Ray traced lighting (highly experimental).** "Ray traced lighting" on the new Ray Tracing page traces rays against the world for the sun's shadows, the darkening in corners and crevices, and light bounced off the ground and walls. It uses the graphics card's ray tracing where there is some and a slower compute path where there is not. Off by default; expect visual artefacts and a large frame rate cost

### Fixed
- **The Android app would not start.** The APK ships SDL3, but the app still asked for `libSDL2.so` and carried SDL2's Java side, and the client no longer exported the `SDL_main` the app calls. It loads SDL3 with SDL3's own Java side and starts the client now (#145)
- **No terrain on a phone.** Terrain loading stopped entirely whenever less than 15% of memory was free, which is where Android keeps a phone by design, so the ground never loaded. Low memory now slows terrain loading to one tile at a time instead of stopping it, and the log says when it does
- **Spell effects started part-way through their animation.** A cast began at a random frame, the way world doodads do so a field of them does not move in step. Spell effects start at their first frame now, and lava, portals and other placed effects keep their random start (#143, thanks @banishlight)

### Changed
- **Game data pushed to a phone needs one more step.** Files `adb push` writes into the app's folder belong to the shell user, and the app cannot open them until they are opened up. The README's Android steps add `adb shell chmod -R a+rwX` after the push, and say to open the app once before pushing

## [v3.1.37] - 2026-09-22

### Added
- **Volumetric fog and light shafts.** "Light shafts and mist" on the Detail page (Off, Low, Medium, High) fills the air with a mist that light passes through: the sun casts shafts past trees and buildings where the shadow map says it reaches, and torches, lava and other local lights glow in it. "Mist density" on the Graphics page sets how thick it is; rain, snow, dawn and foggy zones thicken it further. It fades out at night with the sun
- **Sun shafts.** "Sun shafts" on the Graphics page draws rays from the sun through gaps in trees and between buildings when you look toward it, over the finished picture
- **Screen recording.** `/record` starts recording the game window to an MP4 with the game's sound, and `/record` again stops it. Files go to `.wowee/recordings` in your home folder. On a Mac it encodes on the GPU with VideoToolbox; elsewhere it uses the hardware encoder if there is one, then software
- **Scroll speed.** "Scroll speed" on the Interface page sets how far the wheel or a trackpad scrolls the interface's windows

### Fixed
- **Scrolling a window jumped half a page at a time, and a trackpad raced through it.** A scroll frame moves half a page per notch of the wheel, and a Mac trackpad reports a swipe as pixels, which came through as dozens of notches, so even a slow swipe went through the quest log pages at a time. A scroll bar glides to where the wheel sends it now, a trackpad moves it by fractions of a notch, and a trackpad's travel is scaled to a wheel's
- **A flying mount flew into steep hillsides and through them.** Flight used the same step-up limit as walking, so any slope that rose faster than that in a frame was treated as out of reach and the mount went into it. A flight step that meets the ground now stops at the surface and slides along it: a gentle rise is skimmed, a steep one climbed slowly, and a sheer face stops the mount. A mount already inside a hill is put back on top of it
- **Entering a building at an angle could leave the player walking inside its floor.** A raised floor sits a yard or so over the ground it is built on, and once the feet dropped to that ground at the doorway the floor was out of reach. Standing on the ground with a building's floor across the footprint at waist height puts the player back on the floor, and the log says so
- **The action bar's range colour did not keep up with the player.** Range was measured from wherever the player had last logged in, teleported or landed from a flight, so a spell in reach showed red. It is measured from where the player is, edge to edge with both combat reaches as the server measures it, and a spell's minimum range counts
- **Spell tooltips ran off the side of the screen.** A spell, talent, recipe or item description was one unbroken line that set the tooltip's width. Descriptions wrap now. Text too long for a single-line box, such as the resolution in the video options, is cut with "..." rather than losing its first characters
- **Corpses with loot did not sparkle.** A lootable corpse shows the game's loot sparkles now, and they go when it has been looted
- **Some zones played no music.** Twenty-two of the client's own zone music paths did not exist in the game's files - Tirisfal, Duskwood, Darkshore, Teldrassil, Ironforge, Thunder Bluff and Darnassus among them - and each one failed with "Could not read". They are corrected, and any path the loaded data does not have is dropped with one warning
- **The installed Mac app wrote its log inside itself.** It went to `Contents/Resources/logs` in the app bundle, where only Show Package Contents finds it, and changed a signed app on every run. The app writes to `~/Library/Logs/Wowee/wowee.log` now, which Console also shows

### Changed
- **Attacking or casting at a target no longer turns the player to face it.** The original client does not; a target behind the player has to be faced first. "Turn to face the target (debug)" in the Combat settings turns it back on

## [v3.1.36] - 2026-09-22

### Added
- **`wowee_assets --import-later <later install> [data folder] [expansion]`.** The asset builder's later-client step from a terminal: the repair of earlier imports, then the import over creatures, the world and items. Running it again is how models an earlier import brought get the skins their display rows name, which before could only be asked for by clicking through the window

### Fixed
- **A flying mount could not take off, and did not land.** Space jumped instead of climbing, and when it did climb, the ground check pulled the mount back to the floor every frame. Space takes off now and climbs from the first frame; flying down onto real ground lands, after which the mount runs, falls and jumps like any other. The client sets the flying flag the server reads flight from as it takes off and clears it as it lands, and says so in the log, along with whether the server allows flying where the player is
- **Flying mounts ran and stood in the air.** The animation table numbered everything above 145 the way a later client does, so the mount's Fly and Hover were asked for by numbers 3.3.5 gives to other animations, which no mount has. IDs 146 to 505 are 3.3.5's own now, from its AnimationData.dbc, and a flying mount flies, hovers, and banks while it strafes
- **A flying mount on the ground strafed on its in-air bank.** A flying mount's strafe animations are the lean it takes in flight, and only fliers carry them, so strafing on the ground leaned the mount over while it slid sideways. On the ground it strafes on its run
- **Flight followed the camera, not the mount.** Orbiting the camera to look around changed where W flew. Flight goes where the mount faces, at a pitch that follows the camera only while the camera steers
- **Clicking an object from a flying mount dismounted the player in mid-air.** A node or a chest clicked by accident, or a hostile right-clicked, took the mount away, and the player fell. With Auto Dismount in Flight off, the default, a click in the air does not dismount. Nor does a click on an object out of the server's reach, which cost the mount and did nothing
- **The sky swapped at zone borders with a hard edge.** One zone's sky model was held until the player left its area and then replaced in a single frame, while the sky colours had been blending across the same border all along. Hellfire's nebula stopped at a line, with Terokkar's pale blue already behind it, and then popped. Each sky model now fades by the weight of the lights that name it, so the sky and its colours cross the border together. The sky's blending also runs by real time, where it used to assume sixty frames a second
- **Telaar's quest givers and vendors would not talk to an Alliance character.** The standings the server sends leave out where each faction starts for the character's race and class, which the client has to add from Faction.dbc. Without it, an Alliance character, who starts at -1200 with the Kurenai, showed as Neutral while the server held them at Unfriendly and refused them in silence. Standings include the starting value now. The client had also called any faction with a starting standing below zero hostile, so all of Telaar came out hostile and a right-click on a quest giver attacked. A faction with a standing is hostile only while the player is at war with it, as the server says, and a unit's reaction, name colour and tooltip follow the standing
- **An NPC's announcement named the reader, not the player it was about.** "$N has defeated the hero of the Warmaul" is heard by everyone nearby, and it was filled in with each reader's own name. It names the player the server says the line is for now, and waits for that name when the client does not know it yet. Gender and class switches in the text follow that player too
- **Guild events came out as guild chat from yourself.** "[Guild] [You]: [Guild] Coggs has come online." They are system lines in the game's own wording now
- **Legion mounts and creatures from an earlier asset pack wore skins that did not fit.** An earlier pack filed some models under guessed names: what it installed as the riding horse is Legion's multi-saddle horse, three thousand vertices, where the model at that path is the horse 3.3.5 ships. No skin the game names for that path can fit it. The asset builder removes such an import, so the extracted model is drawn again, and it keeps imports within a tenth of the right model's size, which are the same model with small edits

### Changed
- **An NPC that does not answer is named in the log.** A server that refuses a conversation says nothing, so a refusal looked exactly like a click that never happened. The log says when a hello got no answer, where the server has the player at that moment, when movement is being held back from the server, when a window closes by itself, and when a talk goes to a creature the server regards as Unfriendly or worse

## [v3.1.35] - 2026-09-21

### Added
- **The world map in a window of its own, with the quest log beside it.** "Map in its own window" on the Display page opens it - the first time on another monitor than the game's, afterwards wherever it was left. It shows the zone you are in and follows you from zone to zone, and it can be zoomed and clicked like the map in the game; left alone for a while, it comes back to your zone. Beside it are your quests by zone, the zone you are in first, with each objective and how far along it is. Choosing a quest shows its zone and shades the areas its objectives are in, the way the game's own quest map does, and the box beside each one tracks it. Keys pressed while it has the focus go to the game, and closing it with its own close button turns the setting off. It is drawn with the game's frame and never makes the game wait for it

### Fixed
- **Full screen came back on after unticking it and pressing Okay.** The Resolution page's Windowed box is retired for the Display page's Fullscreen row but still registered with the Video window, and opening the window refreshes every page, which stores each box's current value - so the hidden box held "full screen", and Okay wrote it back. Retired controls are cleared immediately before Okay, Cancel and Defaults now, which also covers the hidden vertical sync box
- **Muting and pressing Okay unmuted the game.** The same fault a page at a time: the game's own Sound page is out of the list but still registered, and its Okay put back Enable Sound as it was when the window opened. The retired graphics page could undo a view distance the same way, and the retired Interface pages their own rows. A retired page does nothing on Okay, Cancel, Defaults or opening now; whatever of theirs this client uses is a row on a page of its own, which does its own saving
- **Okay could switch the monitor's display mode, or move the window off its screen.** The video panel hands the resolution it read when it was set up back on every Okay, changed or not, and it was answered from the window's size - which going full screen changes. Okay then applied the row read earlier: full screen, that switched the monitor to the mode, and windowed it resized and moved the window. It is answered from the chosen resolution now, and a resolution that is already the chosen one is not applied again
- **Opening an options window wrote every slider's setting back.** Moving a slider to its setting fires the same handler a drag does, so each open applied and saved every slider again, and as the float the slider holds - a fog strength of 0.4 went back as 0.40000000596046. Only a drag writes now
- **Cancel with nothing changed applied every setting again.** On the Video window that was thirty-one of them: full screen chose the display mode again, vertical sync rebuilt the swapchain, anti-aliasing its pipelines. Cancel puts back only what changed, and Defaults resets only what is not already at its default
- **Some settings went back at the next start.** Settings bound to a CVar are applied from the CVar store over the settings file at start-up, and several routes changed the setting without the store. A graphics preset lost its view distance and ground clutter; the nameplate key was never saved at all; the minimap menu's rotation, square shape and creature dots were not saved either. Minimap rotation was also switched off at every start, and the next save wrote that to the file. All of them go through the setting's own setter and save now. The client's own settings window drew Mouse Sensitivity twice, and the second copy went round the store; it is gone
- **An action knocked off the bar could not be put back.** Dragging an action off a button empties the slot, and dropping it back on the same button is how it returns - but the drop skipped the frame the drag started from, so the action stayed on the cursor until the next click or Escape removed it for good. Dropping onto a button that held an action also lost that action; it is a swap now, as in the game, and the one that came off is left on the cursor
- **Scrolling the world map's quest list zoomed the map out.** The wheel and the right-click that step the map back reached it wherever the cursor was. They act only while the cursor is over the map
- **Warmaul Reavers in Nagrand, and creatures like them, wore skins painted for another mesh.** A creature's skins are not in its model: its display row names them, and the later client kept those rows while repainting the files at those paths for its new meshes. The asset builder brought the new mesh and left the old skins, so the ogre was dressed in art laid out for the model it replaced. It brings the later skins the display rows name now. Assets built before this need the builder run again with the later install
- **The Detail page's "Effects" heading sat alone at the foot of the first column.** A heading that only just fitted stayed there while its first control went to the top of the next column. A heading is kept with its first control

### Changed
- **The talent frame lets unlearned picks go when it closes, and lights the talents that have points waiting.** A pick was drawn only as a rank number, so which talents had points waiting was something to read off every button, and a half-made plan was still there the next time the frame opened. Right-click still takes one point back
- **An aura this client has no spell for is named in the log.** It shows on the buff bar as "Unknown" with no icon, and nothing said which spell it was - usually one of the realm's own, which only a patched client knows the name of. The first time each one appears, the log gives its spell id, whether it is a buff or a debuff, and its caster
- **Switching full screen and changing the full screen display mode are logged at warning.** Several things can do either, and a report that full screen "did not stay" was otherwise a guess at which

## [v3.1.34] - 2026-09-21

### Fixed
- **A login went through and the world never loaded, after building assets with the builder.** Four files describe each expansion to the client - `expansion.json`, `opcodes.json`, `update_fields.json` and `dbc_layouts.json` - and they ship with the client rather than coming out of the game. The client reads them from the folder the extraction is in, and the extractor does not write them: only the macOS extractor app copied them across. So assets built by the builder inside the client, or by `wowee_assets` opened directly, sat in the per-user folder with no `expansion.json` beside them. The client found no expansion there, opened no assets, and could log in and go no further. It copies its own four in at every start now, replacing any that differ - which also means a copy left behind by an older build no longer goes on answering after an upgrade, the way an out-of-date `dbc_layouts.json` once took every profession window away
- **The integrity hash and Warden looked for the game's executable only beside the client.** The extractor keeps a copy of `WoW.exe` with the assets, in the folder they were built into, and both went looking in `Data/` next to the client - which is not where the builder puts anything. Both search the data folder being read first now. The warning when nothing is found names where the executable was expected, rather than the last folder tried, which on every run was a folder in Downloads that nobody had
- **Two threads could read and write the table cache at once.** Loading a table looked it up and stored it without the lock that guards the cache, and one caller does that off the main thread - so a lookup could walk the table while another thread's insert was rebuilding it. Both take the lock now; the load between them does not, and two threads loading the same table get the same copy

- **A new chat window docked beside General and Combat Log would have had no tab.** The interface sizes the dock's tabs from its scroll frame's width before it has placed that frame, gets a tab size of zero and divides by it, and the result - not a number - went straight through the scroll frame's range check, which is only ever "below zero" or "past the end". The strip every added tab sits in was positioned nowhere and stayed there. A scroll offset that is not a number is now zero

### Changed
- **The log writes your home folder as `~`.** Almost every path it records - the data folder, the config, the log itself - is under it, so a log attached to a bug report carried your account name on line after line, and it had to be removed by hand
- **The note in the macOS disk image describes the asset builder.** It still walked through a Terminal window and a folder chooser that the builder replaced
- **Clicks and the commands keys send to the interface are logged at debug.** Every click wrote one or two lines at warning, and opening some panels wrote a dozen lines of Lua, so the lines that point at a fault were buried. A click a frame refused still says why at warning, and `WOWEE_LOG_LEVEL=debug` brings the rest back
- **The asset builder takes models whose missing textures are never drawn.** A later model often names a reflection or environment map in a slot no part of it draws - about one in six of the models it brings over - and the builder refused the whole model when that file was not in the install. It refuses now only when something draws the missing texture, and otherwise writes the model with that name cleared, so the client does not look for the file or warn that it is missing
- **The asset builder repairs what earlier imports left behind.** Before it imports, it clears the name of every texture an already-imported model names, that exists nowhere, and that nothing in the model draws - the pipeline before this one wrote a sixth of its models that way, and the client went looking for each file every time the model loaded. A missing texture something does draw is left alone and counted. It also stopped refusing a creature over a leftover name on a skin slot, which the client fills from its own data and never loads by name
- **The frame check at load and on entering the world logs at debug.** Its roll call of hidden and unbuilt frames is two screens long and ran on its own twice a session. `/fxcheck` still prints it in full
- **A warning at every login about the voice chat message, which this client never shows.** The check for text wider than its box read the box of a hidden page, and a hidden page's boxes are whatever they were last worked out to be. The retired voice chat page's message was last worked out inside a one-unit frame, while the page was still being built. The check looks only at what is on screen now. The message also reports the width of its text, which the page's own code sizes its frame from - a label declared with no position and no size of its own is as wide as what it says
- **Ground clutter and creature models are logged at debug.** Which model each creature draws, a humanoid NPC's face and skin, and each tile's clutter counts wrote around twenty lines a session at warning. A tile that ends up with no clutter at all still says so at warning
- **A Broken NPC no longer warns about a torso texture.** The game's own tables name a torso layer for Broken males that was never shipped. Dressing the NPC already skipped it; loading its textures ahead of time did not, and asked for a file that is not there
- **Loading the interface logs a summary rather than every file and every name.** Each file FrameXML loaded and each optional name it looked up wrote a line at warning, over three hundred on every load. They are at debug now; a file that stops making progress is still named, and the report at shutdown still lists every real gap
- **The missing-API report no longer names the raid browser's list.** `LFRRaidList` is a variable the interface sets itself the first time the browser is filled and reads, guarded, before that - it is nil in the real client at that point too. It is counted with the other names the interface reads while they are nil by design

## [v3.1.33] - 2026-09-21

### Fixed
- **A page with a picture on it showed the picture's HTML instead.** Item text comes as plain text or as a small HTML document, and the page decides which by whether it opens with `<HTML>`. This client drew every page as plain text, which is right for most letters and books and wrong for anything carrying an image or a heading - Gordawg's Imprint is one `<IMG>` tag and nothing else, and it opened to the tag spelled out on the parchment. The page reads the HTML now: paragraphs and headings with their alignment, line breaks, links, and pictures at the size the tag asks for or their own, narrowed to fit the page when they are wider than it
- **Nothing could be typed on the login screen.** Introduced in v3.1.31. Its fields are the client's own controls rather than the interface library's text boxes, and they read what is typed from the library's queue - which only fills once SDL is asked for text input. SDL2 left that on for the whole session; SDL3 leaves it off until asked, and the one place that asked for these fields did so on Android alone, where it raises the on-screen keyboard. The fields took focus, showed a caret, and received nothing. Asked for on every platform now, and the same goes for character creation
- **Building from the containers, the Arch PKGBUILD or the vcpkg manifest still asked for SDL2.** The move to SDL3 in v3.1.31 changed CMake and CI and left the other routes in: the container images installed SDL2 and could not configure, the PKGBUILD depended on `sdl2`, vcpkg fetched `sdl2`, and a `.deb` made with CPack depended on the SDL2 runtime rather than the library the client loads. All of them name SDL3 now, and the Linux image builds it from source, as CI does, since Ubuntu 24.04 does not package it

### Changed
- **The README and the documentation describe the client as it is.** They had fallen behind SDL3, Vulkan 1.3, the asset builder in the client, the server list, controllers and the FrameXML interface, and several said things that were never so - the SRP generator and modulus size, which key does what, where the Warden cache lives, and a set of build options, settings and environment variables that do not exist

## [v3.1.32] - 2026-09-20

### Fixed
- **The bottom action bar was gone.** Introduced in v3.1.31. Retiring the interface's own action bar checkboxes took them off their panel, and the panel's control list is what the interface walks to set up each control - which is where `SHOW_MULTI_ACTIONBAR_1` and its three siblings are assigned. Nothing assigned them, so the function that decides which bars to draw read nothing and drew none of them. The controls are back on their panels and keep their setup; only the cached value that made them write over the Display page is cleared
- **Chat took nothing but the slash that opened it.** SDL2 delivered typed characters from the start and SDL3 does not - it has to be asked, per window - and the interface library this client draws its own windows with turns the asking off again whenever one of *its* text boxes loses focus. So every interface edit box got key presses and no characters: the slash appeared because the code that opens the chat box puts it there, and nothing after it arrived. Asked for now whenever one of those boxes has the keyboard

## [v3.1.31] - 2026-09-20

### Changed
- **Frames are paced in integer nanoseconds off a monotonic clock.** The loop worked in float seconds taken from a millisecond timer, which at 144Hz rounds away a real part of a 6.94ms budget - and `high_resolution_clock` is wall time on libstdc++, so a clock correction landed in a frame delta as a jump or a negative. The pacer sleeps to within a margin it measures on the machine it is running on and spins the rest, rather than sleeping the whole budget and taking the overshoot on top: frame-to-frame jitter measured here went from 0.780ms to 0.074ms. Windows holds a 1ms timer period for the run
- **The desktop build is on SDL3.** SDL2 is in maintenance, and the nanosecond clock the pacing above wants is SDL3's. Rendering came out byte-identical to the SDL2 build, which is what the migration was checked against
- **Vulkan 1.3 is the target.** synchronization2 and dynamic rendering are core there rather than extensions, so the paths that carried a core version and an extension version of each now carry one. Most hardware from the last several years has it
- **The log says when vsync changes and when the swapchain's present mode follows.** Four things can set vsync and none of them said so, which is how the fault below stayed a guess for as long as it did
- **The shadow pass records with dynamic rendering.** The first of the eleven passes converted off VkRenderPass, and the one with least to lose by it: one depth attachment, no colour, no resolve, and the hazard its render pass declared is one an explicit barrier beside it already covers. Nothing should look different. If shadows do look wrong, `WOWEE_VK_NO_DYNAMIC_RENDERING=1` puts that pass back on its render pass for the run, and the log names which of the two it used

### Fixed
- **Vertical sync switched itself off again when you left the video options window.** Blizzard's video panel has a vertical-sync checkbox that this client retired in favour of the Display page's own row - but hiding a control does not retire it. Okay walks the panel's control list and writes every entry's stored value back to its CVar whether it changed or not, so the hidden checkbox replayed the value it read when the interface loaded, and that CVar is bound to the setting the Display page shows. Turn vertical sync on, press Okay, and it went off. Windowed mode and gamma sat behind the same loop. The retired controls leave the list now as well as the screen
- **The world editor had been left behind by the SDL3 migration.** It is off the default build, so nothing compiled it until CI was told to, and it was reaching for an ImGui backend and an event field that SDL3 had moved

## [v3.1.30] - 2026-09-20

### Added
- **The asset builder is in the client.** Somebody who installs WoWee and has extracted nothing reaches a login screen they cannot get past: the callbacks that carry a login through are the ones that need assets, so an account could be typed and nothing happened. The client now opens the builder instead, drawn from the same panel the standalone `wowee_assets` window draws - the whole of it is ImGui against the job and scan code, so one source serves both, one through SDL_Renderer and one through the client's Vulkan. It is styled as the page it stands on: cream paper, brown ink, the login card's own crayons, and sized by the figure that card sizes itself by, having first come out at ImGui's fixed thirteen pixels and read as fine print beside it. A build still wants the client reopened afterwards - the asset manager, the DBC tables, the model and terrain loaders and the addon environment are all built once at startup from a path that was empty, and the glyph atlas cannot be rebuilt mid-session
- **"more options" on the login screen reaches it too.** The builder was only ever seen on a first run, so adding a second game to the same folder, or rebuilding the one that is there, meant going and finding a separate program. Opened this way it offers a way back and says what it is for; a first run has nowhere to go back to and does not
- **Extraction says how far along it is.** It is the long stage of a build - minutes on a real game - and the bar counted whole stages, so it sat on a boundary throughout and read as a hang. The extractor reports every 128 files and once at the end, the bar fills within the stage, and the log names a figure every few thousand files so there is something moving to look at
- **ChromieCraft is in the server list.** It is the server this client is developed against, and its address was something to go and look up
- **The client says when a newer version has been released.** It asks GitHub for the latest release once at startup, on a thread of its own, and puts the tag beside the version in the corner of the login screen when it is ahead of the build in hand. A bug reported against a version that was corrected weeks ago costs both sides the whole exchange to discover that. It downloads nothing and installs nothing - where to get it is the player's to act on - and "Check for new versions" in Interface turns it off

### Fixed
- **The login screen asked for an account on a server it never named.** Which realm you are logging into is the question that comes before who you are, and it sat three rows down behind "more options" - while a first run defaulted the address to `localhost`, a server nobody new has. The list is in the card now, above the account it belongs with, and carries the servers this client is known to work against. Choosing "somewhere else" still opens the address box, which is all that stays behind the disclosure
- **A whisper you sent came back addressed to you.** FrameXML prints one with `CHAT_WHISPER_INFORM_GET` - "To %s: " - which reads the second argument of the chat event, and that argument was the sender. On your own whisper the sender is you. There are two paths that announce a message and only one had been fixed; the one that had not is the one an outgoing whisper actually takes, the server's own echo being dropped in favour of the row the client makes on send
- **The first step of a build described the build rather than the choice.** "Where is your game?" over "the World of Warcraft folder you want to build from" names what the program then does with the answer. Somebody deciding which of two installations to point at is choosing whose art and sounds they will be looking at, and it says so
- **The builder's last button ran past the edge of the card.** Its three buttons had fixed widths that added up inside the standalone window and stopped adding up once the client drew the panel larger. They are shares of the width available now, so the row fits whatever it is given

## [v3.1.29] - 2026-09-20

### Fixed
- **The quest tracker stayed empty at login until you opened the quest log and ticked something.** Which quests are tracked is restored from the character's config at login and kept by the client rather than in the interface's saved variables, and neither of the two places that change that set told the interface anything: not the restore, and not any later track or untrack. WatchFrame does not poll - it redraws on an event or not at all - so the quests were tracked, the tracker knew nothing of them, and the only thing in the whole client that forced a redraw was the quest log's own track button, which calls WatchFrame_Update directly and bypasses the event bridge entirely. That is why ticking anything fixed it and nothing else did. Setting a quest tracked fires QUEST_LOG_UPDATE now, and the login resync fires one more once the quest log and the tracked set have both settled - the first moment both are known good, the restore having happened well before the interface was loaded enough to hear about it
- **A macro dragged off the action bar vanished instead of landing where it was dropped.** Picking an action up tags the cursor with what it is carrying, and the tag for a macro fell through to a generic "action" kind that PlaceAction had no branch for. So the macro left its slot, rode a cursor with no icon on it, and was discarded on the drop - onto another slot or back onto the one it came from, it made no difference. Spells and items were tagged correctly and were never affected, which is why this looked like the action bar half-working rather than a fault in one kind of thing. It carries its own icon now, and the cursor kind that could be produced but never placed is gone
- **Hovering an equipped item said nothing about its durability.** Both the bag and the paperdoll build their tooltips from an item's template id, and durability belongs to the instance - so the line was simply absent, while the bag window's own tooltip, which reads the instance directly, had been printing it the whole time. Appended from the instance now, and coloured the way that one colours it so the two agree
- **An extraction came out with no DBCs and no interface.** DBFilesClient and Interface live in the locale archives, and which locale that is was asked of the folder the person named - which is the game folder as often as Data, and the locale folder is inside Data. The asset manager never asked at all. Either way the locale archives went unopened while the base ones extracted perfectly, so world, character and creature arrived and the two things the client cannot start without did not. The locale is resolved against the Data folder the extractor found, after it has found it, and an install that genuinely has no locale folder now says so instead of going quiet about it
- **The asset manager opened beside a console it never writes to, and the extractor answered a double-click with a usage message nobody could read.** The window was built as a console program, so Windows gave it a console; it is a windowed program now, and the startup failures it used to print to stderr go to a message box, there being no console left to print them at. asset_extract - the one people find in the folder and click - hands a double-click over to that window when it is installed beside it, and says where the window is when it is not
- **Closing the asset manager while it was saving or installing a pack could crash it.** Both workers write their progress through the window's own state for as long as they run, and both were detached, so closing the window left them writing into something already destroyed. They are held and waited for now, the shape the build job was already using
- **A release could ship with no way to build assets for it and say nothing.** Only the macOS package insisted the asset tools were present; Windows and Linux copied them if they happened to be there and packaged happily when they were not - which is how the asset manager came to be built for weeks and packaged never. All three require them now, and the window's own libraries are collected for it rather than inherited from the client's by coincidence

## [v3.1.28] - 2026-09-14

### Added
- **The controller scheme fits the controller in hand.** SDL resolves every pad to one shape, so most of what this needed was to stop assuming that shape is an Xbox pad. Face buttons are read by position rather than by the letters printed on them, because SDL's default is by label and Nintendo prints its letters the other way round - the button this client jumps on would have been the right-hand one on a Switch pad and the bottom one everywhere else. They are then named as the pad in hand names them: A on an Xbox pad, Cross on a PlayStation one, B on a Switch one, so the settings panel and the line in the log send a player to the button under their thumb. PlayStation, Nintendo, Steam Deck, Luna, Stadia, Shield and a virtual pad all have their own names; anything SDL has no family for gets the Xbox ones, which is what its mapping already says it is
- **A pad with back buttons reaches four more action slots without a modifier.** The scheme puts six on the face and the D-pad, and the other six behind the left bumper. Four paddles - a Steam Deck's L4, R4, L5 and R5, an Elite pad's P1 to P4, a DualSense Edge's - take slots 7 to 10 with nothing held down, in SDL's own geometric order, so the top pair are the two nearest the index fingers on every pad that has them. The share, capture and microphone buttons are one button to SDL and take a screenshot, which is what that button is for on the pad it came from. None of it is offered on a pad without it: the settings panel lists a row only when SDL says the button is there
- **The pad's own scheme is in the game's Key Bindings panel.** It was written in C++ and pressed keys directly, so the one screen that exists for finding out what a button does showed Action Button 3 on "3" and said nothing about the D-pad - a player who opened it saw a controller bound to nothing and had no way to change any of it. The defaults are seeded into the binding table as second keys now, read off the same table that performs them so the two cannot drift, and the buttons are named as the pad in hand names them: the panel reads Square and D-pad up rather than PAD3 and PADDUP, because FrameXML looks a key's display name up in a global and 3.3.5 predates controllers. Three of them stay the client's own, having nothing in the interface's vocabulary to be - the bumper that is only a modifier, the button that raises the pointer, and the stick click that sits down. Target Nearest Enemy was listed as unbound while Tab has always done it, and now says so
- **The right stick click sits the character down.** It was the last button every pad has that nothing was using - B, Start and Back are Escape and the pointer, and the guide button belongs to the operating system. X sits, and dives while swimming: two things a keyboard could do that a controller could not reach at all
- **A Steam Deck points with its right trackpad.** The touchpad code took the first surface, which on a pad with two is the left one - where a Deck's owner has put a scroll wheel or a d-pad rather than a thumb. The last is the right-hand one, and a PlayStation pad has only one so it is unaffected. The Deck is recognised by Valve's own USB ids and by name, because it reaches SDL by more than one road and neither is reliable alone
- **A controller plays the game, on every platform this client runs on.** SDL resolves a pad on Windows, macOS, Linux and Android to one Xbox-shaped button set, so there is nothing in this that is true of one platform and not another. The left stick walks and strafes, the right stick looks, the triggers zoom, A jumps, B closes, X, Y and the D-pad are the first six action slots and the left bumper held reaches the other six - the client already reads shift as "the bottom-left bar", so the modifier is the same thing it is on a keyboard. The right bumper targets the nearest enemy and the left stick clicked toggles autorun. It drives the client through the same virtual keys the phone's on-screen stick has used since it was written, which is what proves a press carries the whole way: through the movement chain, the animations, and the packets that announce them, with nothing in between knowing where it came from. Escape is the exception - the interface reads that one through ImGui rather than by scancode, so it goes on ImGui's own queue. A pad plugged in mid-session is picked up, one unplugged mid-stride lets go of the keys it was holding rather than leaving the character walking north, and the deadzone is taken radially so that a diagonal push is not two axes both jumping to full speed. Speed, inversion and deadzone are settings; the scheme is one table, ready to be rebound
- **And it points, because looting, gossip and vendors are clicks rather than keys.** Back switches the right stick from turning the view to moving the mouse, A clicks and X right-clicks. The pointer it moves is the real one - warped, so that everything which asks where the cursor is gets the truth, from ImGui down to the client's own picking, and only the press is synthesised, through the same two channels the rest of the client reads clicks on. The stick's response is squared, because one stick has to both land on a twenty-pixel button and cross the window: a quarter of the stick is a sixteenth of the speed. Walking and zooming keep working while the pointer is up - a mode that stopped the player stepping out of a fire would be worse than no pointer - and A and X stop jumping and casting while they are the click. The settings panel lists the whole scheme, read off the table that performs it - a control scheme nobody can see is one nobody will find, and nothing on screen would otherwise say that Back gives you a pointer. The pad is read only while the window has focus, because SDL stops updating an unfocused one and whatever the stick last said would stay said: alt-tabbing mid-stride would leave the character walking north until the player came back

### Fixed
- **"No MPQ archives found" on a folder with the archives plainly in it.** Two faults meeting. The panel checked the folder that was chosen *and* a Data folder inside it, so choosing the folder that has Data in it - which is what the field asks for - said "Found a game"; the extraction was then handed the path that had been typed rather than the one the check had verified, and looked only there. And the extractor itself read the one folder it was given. So the check passed, the run failed, and the message named a path with a Data folder sitting in plain sight. The extraction now reads the folder the check found, and the extractor looks inside a Data folder of its own accord
- **The extractor finds the game wherever it reasonably sits.** Choosing the folder that has Data inside it, the Data folder itself, the folder everything was unzipped into with the game one level down, or any of those spelled `data` on a case-sensitive filesystem - all of them are a reasonable answer to "choose your World of Warcraft folder" and all of them work now. The search is breadth-first and bounded, so the nearest copy wins and pointing it at a home directory costs a look rather than a crawl. A folder with no archives but a .zip or an installer in it says the download has not been unpacked yet, which is the likeliest reason and not something a person can guess from "no game archives here"; a folder with neither says how many folders were looked in
- **The Key Bindings panel listed nine bindings that could only ever raise an error.** Five to drive iTunes and four to work a movie recorder, all of them `platform="mac"` in Blizzard's own bindings.xml: the original client shipped them only in the Mac build, where features stood behind them. Their bodies call MusicPlayer_PlayPause, MovieRecording_Toggle and the like, and nothing defines those - not FrameXML, which never did, and not this client, which has neither feature on any platform. They are skipped where they are declared rather than tested against the platform this is running on, because "mac" meant the Mac build of a client with a music player to remote-control, and being on a Mac is not the same claim
- **Binding a key to anything it was not already bound to threw an error and bound nothing.** GetBindingAction answers with the command a key holds; ours answered nil for a key holding nothing, where the real client answers an empty string. The game's own key binding panel tests `oldAction ~= ""` before looking that command up, and nil is not equal to "" - so every press of an unheld key went into that branch with nil in hand and threw "bad argument #1 to 'GetBindingKey' (string expected, got nil)" out of OnKeyDown, before the new binding was ever set. A controller button is the case where the key is always unheld, which is why it looked like controller bindings in particular did not work
- **This client's own page in the game's options frame drew a third of itself outside the window.** Every width on it was 560, which is not a number from anywhere: the frame the game puts these panels in is 648 wide and the container inside it 413, so the rules ran out past the border and the text beside them wrapped against nothing. The heights were guesses too, and three were short - the About block claimed 42 where four lines of that font are 58 - so the client's name and the author's line were drawn over the Okay and Cancel buttons. The widths come off the container now and the heights were measured, block by block, at the width the panel really has
- **The Names page had four controls laid out past the bottom of it.** Twenty-five controls do not fit on a 413 by 428 panel: the last of them registered, refreshed, answered their values correctly and were not on screen. Nameplates are their own page now, which is the division the settings already made between them - names drawn over heads, and the plates with the health bars on them. The test that should have caught this was reading three constants the panel builder had stopped using when it started measuring its frame, and so was laying the schema out against a panel half again as wide and 64 taller than any that exists; those constants are gone and it measures the way the builder does
- **The player portrait aimed above the face, and a gnome's fell out of the bottom of the frame.** It aimed at 82% of the model's height, which is where the head bone sits on a tauren and a dwarf - and why that number was picked - but not on anyone else: a human's is at 87%, a night elf's at 89%, and a gnome's at 60%, because a gnome's hair and oversized head are 40% of everything above its feet. So the camera aimed 26cm over the top of a gnome's skull. The skeleton has no such opinion. It aims at the bone the head is actually on now, which is right for every race by construction, and is what the creature path already arrives at by another route - the artist's own portrait camera for a gnoll targets within a few centimetres of that model's head bone
- **The quest tracker showed nothing, collapsed itself, and disabled the button that would expand it.** One fault, not three: the panel hides its header and disables that button when it counts no objectives, and it counted none because every watched quest was being filtered out. A quest is dropped unless the current-zone table holds it, and that table is built by matching the quest log's zone headers against the zone the player is in - but a quest whose query response has not landed sits under "Miscellaneous", which matches no zone. A log the server has not finished describing therefore filtered down to an empty tracker. Showing a quest from the wrong zone is a smaller wrong than showing none, so an empty match now falls back to the whole log
- **A spell tooltip said "percent>% of your normal weapon damage".** What percent depends on the spell: SpellDescriptionVariables.dbc holds a row per spell that needs it, declaring names in terms of the player - Sinister Strike's reads `$percent=$?s14072[${120}][${$<opportunity1>}]`, a hundred unless you have Opportunity. Nothing read that table, and the formatter had no branch for `$<`, so it dropped those two characters as an unknown token and left the rest of the name in the sentence. Three constructs are understood now - arithmetic, a conditional on a spell the player knows, and a name declared beside it - and anything outside them fails the whole expression rather than standing a wrong number in a tooltip
- **A tooltip drew its text below its own bottom edge.** Two faults, either of which does it. The sizing pass gave up at the first line that wraps instead of skipping it - and a spell tooltip's description wraps, so the function returned before it ever set a height and the box kept whatever size it had. And a line can carry its own breaks: Spell.dbc writes Eviscerate's description as one string with a newline before each combo point, which the draw honours and the measure counted as one row
- **And the ground then raised that pivot back to where it was.** A second rule kept the pivot two metres above the terrain under the camera, so that a camera behind someone standing at the foot of a hill did not end up inside it. Two metres is an absolute height, and an absolute height undoes any attempt to place the pivot on the character by exactly the amount that attempt moved it: on flat ground a gnome's pivot at 0.65 was lifted by 1.35 and a human's at 1.60 by 0.40, and both landed on 2.00 above the feet. Every race got the same pivot, every time, and which character was being followed made no difference - which is why three separate fixes to the pivot changed nothing on screen, and why zooming in on a gnome kept putting them at the bottom of the frame with no hill in sight. The clearance is measured at the camera now, which is the thing that has to clear the ground, and against 60cm rather than two metres: flat ground lifts nobody, and a hill behind the character still does. It is said in the log when it starts and stops, because a camera moved by the ground rather than by the player is otherwise indistinguishable from one that is just wrong
- **The camera orbited a point above a short character's head.** The pivot was a fixed 1.6 metres above the feet, and a metre is a different part of a gnome than it is of a tauren - so zooming in on a gnome zoomed into the air above them and the camera turned around that. Scaling it by the character's own height was not enough: measured against the head bone afterwards, that put the pivot between 81% and 92% of the way up to the head for every race in the game, and at 126% for a gnome female and 132% for a gnome male, still a quarter of a metre above the bone on a character 1.3 tall. A gnome's head and hair are 40% of its height where everyone else's are 15%, so the height says nothing about where its face is. The setting is read as a proportion of the head bone it was chosen against - a human male's, at 1.843 - and applied to the head bone of whoever is being followed: a human's camera does not move at all, a night elf female's goes 1.72 to 1.77, a tauren male's 1.75 to 1.64, and a gnome male's 1.00 to 0.65. A frame that cannot answer keeps the last answer, which is how this rose again on a doorstep: entering a building re-registers the instance, the bone query returns false for a frame, and treating that as "no head bone" dropped a gnome back to 0.88 and left it there. The height and the head bone are both stated when they change, because "still too high" can mean nothing was measured or that it was and the proportion is wrong, and nothing said which
- **A dual-wielding character shuddered instead of swinging.** Which hand a swing uses was chosen where the animation is resolved, which runs on every frame the swing lasts - so the animation alternated between the main-hand and off-hand attacks sixty times a second and the character stood there vibrating. The turn is taken when the swing begins now. With one weapon there was no second animation to alternate with, which is why it only ever showed with two
- **Some creatures drew untextured where an imported model carried a texture name.** Only a type 0 slot names its own file; every other type is a slot the client fills - the body and hair from CharSections, the monster skins from CreatureDisplayInfo. A name on one of those is leftover from whoever built the model, and this loaded it anyway. It reads as nothing on the shipped data: of 946 creature models and 38 character models not one names a replaceable slot, and the only three among 8205 item models point at Blizzard's own build machine. Imported models are another matter - 103 of 784 from a Legion installation carry Legion paths this installation does not have, which is why the boar asked for "maehne" and its mane drew bare
- **The importer wrote creatures the data cannot dress.** A creature is textured from its CreatureDisplayInfo row, and that row names as many skins as the model it shipped with wanted. Legion's boar carries a second monster-skin slot for its mane where 3.3.5's names one, so the mane draws untextured however well the rest of the conversion goes. 46 of 784 imported models are in that position, and are refused now
- **A creature skin that failed to load said nothing.** The row named it, the path was built, and the file behind it did not arrive - the slot kept whatever it had and the creature drew wrong with no line anywhere saying which texture was missing

## [v3.1.27] - 2026-09-13

### Added
- **Several games can be built into one folder, and the client offers the choice at its login screen.** Each game lands under its own name in the destination, so building a second one adds to it rather than replacing it - and the asset manager says which are already there, because otherwise a second build into the same place looks like it overwrote the first. Saving that folder as a pack gives one file holding all of them, named for what it holds rather than for the last thing built. The client's Assets row moves out from behind the "more options" link and into the card itself, and appears only when more than one set is installed: with one there is nothing to choose and the row is a question with a single answer
- **`wowee_assets` and the client agree on where the assets go, on every platform.** The client looked in `~/Library/Application Support/Wowee/Data` on macOS and nowhere in particular anywhere else; the asset manager wrote to `Data/` beside whatever directory the terminal happened to be in. Run the manager from a home directory and it spent eight minutes writing a complete extraction the client would never look at, with nothing on screen saying where any of it had gone. One rule now, in one header both read - each platform's own per-user data directory - and the destination is a field in the window with the rest rather than something with no way to see or change it
- **`WOWEE_SCREENSHOT=<file>` writes a picture of the client and exits.** The screenshot key lives in the in-game HUD, which cannot reach the login screen - and the login card is measured before it is drawn, so a row counted in one place and not the other comes out as a sheet taller than what is on it. Invisible to every test here and obvious in a picture
- **`docs/asset-manager.md`, for the program that now does all of this.**
- **Every game can take the upgraded assets, not just Wrath.** The asset sets were eight fixed combinations, and because each upgrade had to be spelled out against every base it applied to, almost all of them were only ever written against Wrath - so a Vanilla, Burning Crusade or Cataclysm player was offered a plain extraction and nothing else, though the later clients improve their trees and creatures exactly as much. It is two questions now: which game your server runs, and which upgrades you want on top. Cataclysm joins the list of games that can be built, and an upgrade that cannot help a base is not offered for it - Cataclysm is not offered its own trees
- **A pack somebody sent you can be installed.** Saving one has been possible since the packs existed and there was no way to put one back, which made the format a one-way door: the person who built it could hand over a file nobody could open with this. The reader refuses any entry naming a path outside the folder it is installing into - a zip entry's name is chosen by whoever built the archive, and `../../.ssh/authorized_keys` is a valid one
- **Choosing a folder opens the system's own chooser.** A text box was the only way in, and a path is not something most people have to hand. macOS and Windows each have an operating-system call for this and those are what is used - NSOpenPanel and IFileDialog, linked against rather than run. Linux and the BSDs have no such call, and the usual answer of shelling out to zenity or kdialog is a program that may not be installed and a button that silently does nothing when it is not, so there is a browser drawn in the window for those instead
- **The asset manager is drawn in the client's own look.** It shared none of it: a separate program with a separate window, set up from ImGui's defaults, so a tool for installing the game's assets looked like it came from somewhere else. The palette the client themes its panels with now lives in one header both read, and the window draws in FRIZQT - the game's own typeface - wherever an extraction on the machine has produced it, falling back to the built-in face before there is one to find
- **`wowee_assets` takes the two folders as arguments, and can photograph itself.** The paths were droppable onto the window and typeable into it and reachable no other way; `wowee_assets <game> [later client]` is the same two fields for anyone who already has them in a terminal. `WOWEE_ASSETS_SCREENSHOT=<file>` writes a PNG of the window and exits, which is how what a window looks like gets into a bug report from a machine where taking a screenshot is the hard part
- **The asset manager brings models out of a later installation itself, for both kinds of installation.** The step existed in every profile that offers it and did nothing but say so; it runs now, against a Legion install read as CASC and against a Cataclysm one read as MPQ, through one pass that does not know which it is looking at. A later client names a model's skins and animations by id through chunks inside it, an earlier one names them by path beside it - so the importer asks for both and writes whatever answers. 1191 models convert out of a Legion install in five seconds, every one of them parsed back through this client's own loader

### Removed
- **`wowee_assets` did not link on Windows.** SDL.h redefines `main`, and SDL2main is what supplies the `WinMain` that calls it - which the client and the editor both already link for and the asset manager did not, so both Windows jobs ended at "undefined reference to WinMain". Hidden until now behind a compile error earlier in the same build
- **On Windows only the client carried the icon.** `wowee_assets.exe` and `asset_extract.exe` were blank executables in Explorer - and the asset manager now has a Start menu entry of its own, which was a blank one. The installer and uninstaller were NSIS's default icon and the Add or Remove Programs entry had none at all. The icon itself was never the problem: it holds all eight sizes from 16 to 256, every one of them 32-bit, and compiles to 238KB of resource
- **Every package cpack built went out without the expansion profiles.** The nineteen files that say what each game this client speaks is - build number, protocol version, races and classes, opcode table, update-field layout - were symlinked into the build output and never installed, which is a development convenience mistaken for an install rule. The Debian package, the Windows zip and the NSIS installer all shipped without them, and a client that finds no expansion profile falls back to a hardcoded default with nothing to choose at its login screen. The release archives were unaffected: they copy that tree themselves
- **The Windows installer offers the asset manager from the Start menu.** It installed the program and made a shortcut only for the client - and the first thing anyone has to do is the other one, since a client installed beside no game assets starts and says there is nothing to draw
- **`wowee_assets` ships in the macOS, Linux and Windows packages.** It was built and never packaged, so the program that builds the assets reached nobody who installed a release - and the three packages went on shipping the Python window it replaced, which is no longer in the tree. On macOS it sits in the bundle beside the client, its dependencies walked and rewritten with the rest, and the verifier requires it the way it already required the extractor: a client shipped without a way to fill its Data folder is a client that starts and says there is nothing to draw. The Asset Extractor applet opens it rather than driving the command-line extractor through an AppleScript folder prompt
- **The Python CASC reader and model importer, and the backup script.** `tools/casc_extract.py` and `tools/casc_model_import.py` are what the asset manager's own CASC reader and importer replaced - and the importer is the one whose sweep-and-match-by-name approach does not work, which is why the native one asks by path instead. `tools/backup_assets.sh` archived a Data folder, which is what saving it as a pack does. Nothing called any of the three. The Python upscaler stays: it drives `realesrgan-ncnn-vulkan` for an AI upscale that the native Lanczos path does not do, and a test covers it
- **Five functions declared in headers that nothing outside their own file called.** `jenkins96` and `blteDecode` from the CASC reader, `encodeBC3` and `halveStraight` from the texture work, `indexLocalModels` from the importer - each one public API with no consumer. `Extractor::enumerateFiles` goes the same way: public, and only `run` ever asked
- **The Python asset pipeline GUI, which the native program replaces.** 3423 lines across `tools/asset_pipeline_gui.py`, `tools/asset_profiles.py`, `tools/asset_gui.sh` and its documentation. It needed an interpreter with Tkinter built in - which is how this started, with a window that simply did not appear on a machine whose `python3` had none - and it had drifted into disagreeing with the program that replaced it: eight fixed profiles, no Cataclysm to build from, no way to install a pack, and no folder chooser. Two programs offering the same thing differently is a way to send somebody to the wrong one

### Fixed
- **The native importer matched models on the name inside them and matched nothing at all.** The Python it was ported from sweeps every file in the installation and records each model's internal name, and that name is not the name of the file it would replace: Legion's earth elemental calls itself `ElementalEarth2` and lives at `elementalearth.m2`. Across 22169 local models and 732305 CASC files the two never met once, and the pass reported success having written nothing. A path is the same on both sides by construction, and CASC can be asked for one directly through the hash of it, so it asks for exactly the file it wants - 22169 lookups rather than three quarters of a million reads, and the head of each read first so a model the later client did not improve costs four kilobytes instead of the ten megabytes of a character
- **Converted models were left with the old client's animations.** Keyframes moved out of the model after Wrath into files an `AFID` chunk names by id, and nothing fetched them - so a converted model found the 3.3.5 `.anim` files still sitting beside it, written for a skeleton it no longer has. 727 animation files now come across with the models that need them, under the names this client builds from the model's own path
- **A model could be written without the index data it needs.** The skins were fetched after the model was already on disk, so a skin that did not arrive left an installed model with no indices - which draws as a burst of spikes from the origin, worse than the model it replaced. Skins are resolved before anything is written, and a model without one is refused
- **The gate refused models over a texture slot nothing draws.** An unnamed type 0 slot is a model naming its own texture through a chunk this does not read, and the client draws such a slot flat white - but only if a batch samples it at all. `compy` carries one and its single batch draws the creature-skin slot beside it, so the model is fine and would have been turned away. The gate reads the skin's batches and the model's texture-combo list, and refuses only a slot something actually reaches
- **The zoomed-out map answered hovers with zones from a map that was not on screen.** The zone lookup projected the cursor through whichever continent was last open, at every zoom level, so the world and cosmic maps named zones of a continent nowhere in view - hovering a globe labelled it Hillsbrad Foothills. Clicking went through the same lookup, so a click on the cosmic map could zoom into a zone nobody had pointed at. It answers only where there are zones laid out to point at, which is a continent map or a zone map. The marker layers were never wrong here: their projection already declines to answer above continent level, and this is the one path that reached past the view it was drawing
- **The world map's hover highlight was a box the size of the page.** The clickable regions were hand-rounded to a twentieth - Azeroth on the cosmic map ran from 0.05 to 0.95 of the sheet's height, which is the whole sheet - so pointing at blank parchment above the globe highlighted it, and the rectangle drawn around it enclosed most of the page. On the world map Eastern Kingdoms began at 0.55, the middle of the ocean and inside Northrend's box, so pointing at Northrend's eastern half highlighted the wrong continent and whichever was listed first won. Every region is measured off the art now. The box is gone as well where the game ships a glow for that region, which is every one of them: drawn under the glow it was a second highlight in a shape the art does not agree with
- **The world map's zone dropdown was empty on every continent, and choosing a continent did nothing.** Both read the continent's row out of the zone list, through a lookup that insisted the row be a *leaf* - a continent whose parentWorldMapID names the map above it. 3.3.5's WorldMapArea.dbc leaves that field zero on all four continent rows: Kalimdor, Azeroth, Expansion01 and Northrend. So the lookup answered -1 for every continent in the game, which is every continent there is. The code that builds the continent list already knew this and had a fallback for it; the lookup beside it never got one. It now prefers a leaf where one exists, then a row that is not a root, then any row with no area of its own - which is the shape the game actually ships
- **FrameXML's world map drew no background and no explored-area art.** Two bindings, both answering with something the interface then built a path out of. `GetMapInfo` was a stub returning an empty string, so `WorldMapFrame_Update` asked for `Interface\WorldMap\\1` through `\\12` and found none of them - and because an empty string is true in Lua, the interface's own fallback to the world map never ran either; nil is what it wants when there is no zone map. `GetMapOverlayInfo` answered with the raw `WorldMapOverlay.dbc` texture name, but the interface appends the tile index to it and nothing else, so it asked for `CHILLWINDPOINT1` when the file is `Interface\WorldMap\Alterac\chillwindpoint1.blp`. Forty-four missing textures in one six-minute session in Alterac, which is every tile of the map and every overlay on it. The client's own map renderer builds those paths correctly and always has, so the two maps disagreed about where the same art lives
- **A pack could write outside the folder it was being installed into.** The reader refused `..` and a drive letter and believed that covered it, but a name beginning with `/` walks through as a root component - and appending a root to a relative path does not extend it, it replaces it. So an entry named for an absolute path assembled to exactly that path and was written there, with the install reporting success. Absolute names are refused outright now, and the assembled path is checked to be under the destination before anything opens it. The test that was meant to catch this named a file under `/etc`, which no test process can write: it passed on the permission failure rather than on the refusal, and passes on the refusal now
- **The per-user data directory was only ever consulted on macOS.** The call that finds it sat inside the platform branch that changes the working directory, so Linux and Windows went on looking beside the executable for assets the asset manager had written to their own per-user folder - which is the fault this was supposed to fix, half-fixed
- **The asset manager looked for the game's typeface in a macOS-only place.** Written out by hand rather than taken from the rule both programs share, so the window went without the game's face on Linux and Windows
- **A word too long to fit was drawn straight past the edge of whatever it was in.** The interface's text wrapping breaks on spaces and a file path has none, so the message naming where the assets should have been ran out of the card it was on. Long runs are broken between characters now, and never between the bytes of one - and because the height is measured by the same code that draws it, the sheet grows to fit rather than coming out short
- **Packing was only offered for something built in the same sitting.** Coming back to send somebody the assets already on disk found the button dead, though the folder it packs was sitting right there
- **The second installation was asked for at the top, by a box that said nothing about what wanted it.** Most people need no second installation at all, and the ones who do could not tell from the field which of the things below it was the reason. It is asked for beside the upgrade that needs it now, once per installation rather than once per upgrade, and it stays on screen once it is valid so that which one is being used can be seen and changed
- **The game you pointed at is read off the folder rather than asked for.** The archives say which game they came from, and the window had that answer and made somebody pick it off a list anyway - where picking wrong is eight minutes of building the wrong thing before finding out
- **The asset manager drew itself at half size in a quarter of its own window.** On a Retina display the window is 900 points wide and the buffer drawn into is 1800 pixels, and SDL_Renderer does not bridge that by itself - so the interface was laid out in points and put down in pixels, filling the top left and leaving the rest empty. The renderer is told the scale, and the font atlas is built at the size it will really occupy and laid out as though it were half that, so the glyphs land a texel to a pixel instead of being magnified with everything else
- **Two labels ran off the right edge of the window, and one sentence was printed eight times.** The text fields reserved a fixed width beside them for their labels, measured against a typeface that is no longer the one drawing them, so "A later client (optional)" was clipped by the window edge. And with no game folder chosen yet, all eight profiles are unavailable for the same reason and every one of them said so - the loudest thing on the page, burying what the profiles actually differ by. Said once now, and a profile still gives its own reason when it has one
- **Build could be scrolled off the bottom of the window.** Everything was one scrolling page, so a line added anywhere above pushed the one button the program exists to offer out of sight. The questions scroll; the buttons, the progress bar and the log are pinned below them
- **Imported textures were written at the model's own spelling.** Extraction writes every path lowercased, so a texture arriving as `VALENTINESPLANT.BLP` is a second copy on a case-insensitive filesystem and a texture the client cannot find on a case-sensitive one

## [v3.1.26] - 2026-09-13

### Fixed
- **`extract_assets.sh` stopped on its own usage check and extracted nothing.** It asked `${#POSITIONAL[@]}` twelve lines above the loop that declares POSITIONAL, so under `set -u` every run ended at "POSITIONAL: unbound variable" - with arguments or without, since the check runs before either path. A regression from the commit that added `--upscale` on 2026-09-10, which changed the test from `$#` to the new array and left it where it was. Behind it was a second failure on the same line the usage text is reached by: an empty array and `set -u` disagree in bash 3.2, which is the bash macOS ships and the one `#!/bin/bash` finds there
- **The model importer wrote models it could not finish.** Its gate tested that every declared texture slot carries a name, which asks the wrong thing of a creature - skin slots are empty by design and the client fills them from CreatureDisplayInfo - and would have refused 362 of 784 imports. What a broken import shares is a slot of type 0, the model naming its own texture, with no name: Legion names those by FileDataID through a `TXID` chunk this does not read, and the client cannot fill such a slot, so it draws flat white. Five creatures reached an installation that way, an earth elemental among them, whose additive dust shells fell back to sampling its own rock skin and drew as white sheets over it. The model and its skins were also written before the textures were fetched, so whatever had not arrived was reported with the model already installed - the half-written model the refusals exist to prevent - and a texture that failed once was recorded as fetched, so the next model to name it skipped the lookup, found nothing missing and was written anyway

## [v3.1.25] - 2026-09-13

### Fixed
- **Silverpine's trees were missing a section of trunk, and it took three faults stacked to explain it.** A foliage rule put every batch of anything named "tree" onto the alpha-to-coverage cutout pipeline, opaque batches included - and a trunk is one opaque batch over a two-panel atlas whose panel carries a stale alpha hole across its middle, 24% of the texels its own triangles cover, with unbroken bark painted underneath. The trunk lost its midsection and the canopy was left floating. Blend mode 0 means the alpha channel goes unread, so an opaque batch keeps the cutout only where the alpha really is a silhouette, measured rather than guessed: DXT1 punch-through stores no colour under a transparent texel, and a card drawn on a black backing leaves that backing (Alterac's thorn cards sit at luma 6 of 255, Silverpine bark at 86). 133 foliage models stop being holed, 15 keep the cutout they need. Under that, the upscaler had been zeroing colour under alpha on every mip below the base - Pillow's resize weights colour by alpha, so 727 of 823 alpha-bearing sidecars held their art in level 0 and nowhere else, and the trunk went black at any distance. Under *that*, the upscaler's own output where it cannot see: measured against a plain Lanczos of the same source, it drifts 6 units across the opaque sheet and 15 under the alpha, and `dilate_rgb` smeared over what was left. Each fix revealed the next
- **Every doodad and building with pitch or roll was placed at the wrong angle.** Yaw alone is the same rotation under all six composition orders, so flat ground cannot tell them apart and five attempts to settle the order were judged against evidence that could not decide it - Silverpine's chasm bridge, rot (0.5, 90.5, -11), sat visibly askew. MODF stores beside each placement the world-space bounding box Blizzard's own tools computed for it, so the convention can be solved instead of guessed: over the 1469 placements in 3.3.5's ADTs carrying more than three degrees of pitch or roll, the euler triple (rot[2], rot[0], rot[1] + 180) composed Z, Y, X reproduces every stored box to zero error, and the previous mapping is out by a median of 4.3 yards and as much as 120. The signs and the order are wrong together and right together, which is why turning one dial at a time never reached it
- **An NPC wore no bracers, and no belt, boots or gloves either, whatever its display said.** The composite filtered which regions of the skin atlas each equipment slot could paint and allowed the wrist none, so a bracer's ArmLower texture was never composited on the 3814 displays that name one. ItemDisplayInfo already answers that question - a row names a texture for each region the item covers and leaves the rest empty, which is why the player path reads all eight and filters nothing - and the filter arrived with the module in a bulk refactor rather than as a fix, dropping every belt's LegUpper (12790 displays), every boot's LegLower (10597) and every glove's ArmLower (7908) along with the bracers
- **A creature whose CreatureDisplayInfo row names no skin drew white.** 545 rows leave Skin1 empty: 517 carry an ExtraDisplayId and are baked characters that must stay empty, and 28 are creatures with nothing to put in a slot their model marks replaceable. 24 have a sibling that names one - another display on the same model *file*, which is the part that matters, since model 3105 and model 110 are both WaterElemental and 3105's only display is the empty one
- **A lens flare hung in the sky with no sun in sight.** Two causes. `getSunPosition` mirrored a sun below the horizon back up into it, and the flare is its only caller, so the mirror did nothing but invent a sun to draw around at a position no sun was at - and the flare's own height attenuation read the mirrored height as a sun climbing and let it through unweakened. And the flare had no occlusion input at all: it asked whether the sun was in front of the camera and on screen, never whether it could be seen from there. It now samples the camera being inside a WMO, a raycast toward the sun and a 20-sample march of the heightmap out to 600 yards, eased over a quarter second so a hill edge does not snap it on and off
- **The vendor's buyback tab never refreshed.** MerchantFrame redraws it on MERCHANT_UPDATE and no other event, and four of the five places that edit the buyback list changed it silently - both sell paths, the server-owned ring, a rejected sale and a refused buyback. Selling never refreshed at all; buying back refreshed only when the server answered with SMSG_BUY_ITEM rather than a player-field update on the ring
- **The combined bag view showed no empty slots.** A slot button carried an item icon, a rarity ring and a stack count and no art of its own, so a slot holding nothing drew nothing: the squares were there and still took a dropped item, and could not be seen. ItemButtonTemplate gives every slot in the real bags a NormalTexture whether it holds anything or not
- **A four-poster bed swayed like a sapling.** "canopy" is a foliage token because a tree's canopy is one, and InnBedCanopy is the only model in that family that is not a tree. The structure-token ranking cannot settle it - that needs the solid word later in the name, which is what "street" containing "tree" needed "lamp" for - so furniture wins outright. Checked against every model name in a 3.3.5 install: of 22169, one changes
- **The zeppelin crash.** Boarding one and looking away retired a draw-list slot while the model pointer in it still named geometry that unloading the map had freed

### Added
- **A creature display says which model it draws.** The line existed, budgeted to sixty displays, at a level these logs do not carry - so four separate creature questions each began by working out from screenshots what a name draws, while the client knew. It is also what finally showed that an imported override, not the shipped model, was what the client drew: the Elemental Slave loads `ElementalEarth2` at 3830 vertices, and the file the DBC points at is `ElementalEarth` at 1328
- **A bone that has left its model behind is named.** The vertex shader skins by these matrices, so one sitting far from the rest of its skeleton drags every vertex weighted to it out with it - which on screen is a long flat triangle with the skin smeared across it, and reads as a missing texture rather than as geometry. Judged against where the rest of the skeleton is rather than against the model's origin, since a bird's flight path is authored into its root bone and the whole skeleton travels with it
- **`WOWEE_M2_LOAD_DIAG` names every model either renderer takes on.** Creatures and players are drawn by CharacterRenderer and doodads by M2Renderer, and a diagnostic in one of them names none of the other's - three rounds of an elemental's white sheets went into M2Renderer's particle, glow, bone and point-sprite code before it was noticed the creature never goes through any of it. Off by default: an inventory, not a fault, and it was 238 lines of an 884-line log
- **`tools/upscale_textures.py --repair` fixes existing sidecars without re-running an upscaler.** Rebuilds a mip chain that lost its colour to the resize, and puts the source's own artwork back under transparent texels where the backing is painted. 822 repaired, 549 with artwork restored

### Changed
- **A Warden module that was never Blizzard's no longer reports its failure as an error.** The signature check already says the module did not verify, and it is run anyway on purpose so a private server's own module gets its chance. When that module turns out not to be x86 Blizzard code it faults, and three ERROR lines at every login described a fallback working exactly as designed - which is the noise that hides the errors that matter
- **The automatic floor dumps are asked for rather than always written.** Ten lines of every WMO group and doodad near a position, written whenever a floor probe comes up empty - which happens in ordinary play and is recovered from. Ninety-one lines of an eleven-hundred-line session, at the level these logs carry, describing something that then worked. The one-line statement that a probe found nothing stays; `WOWEE_FLOOR_DIAG` turns the inventory behind it back on, and F8 still dumps on demand
- **A lift boards you when its floor is under your feet, not when you are near it.** Standing outside a closed door, or beside the shaft, was enough to be taken along. The deck is a real test against the platform's own geometry now, and a door that opens also stops blocking and plays the one animation it has
- **The indoor camera stops at six yards and pulls in when it collides.** It also no longer collides with M2 doodads, and a scripted view - the barber's chair - holds still rather than bobbing

## [v3.1.24] - 2026-09-12

### Added
- **A CASC installation can be read, and models brought out of one.** `asset_extract` is built on StormLib, so it reads MPQ and stops at Mists; from Warlords on the game stores its files in CASC and a Legion install was 43GB nothing here could open. `tools/casc_extract.py` is the reader - build config to encoding table to index buckets to BLTE - and `tools/casc_model_import.py` converts what it finds, unwrapping the `MD21` chunk whose offsets are already relative to itself, stamping the version this client expects, and fetching the skins named by `SFID` and the textures named inside. CASC holds no filenames, only a FileDataID and a hash of the path, so `--sweep` reads every M2's own name back out - 64134 of them across 732305 files in 140 seconds - and that list is what makes any of it addressable. `--prefix` takes a subtree and `--better` keeps only what the later client draws with more geometry, measured against what the client actually resolves rather than what it shipped, so "every model in Elwynn worth replacing" is one command. `tools/db2_read.py` reads WDC1 alongside it, which is how a later client can be asked where it uses a skybox
- **`docs/upgraded-assets.md` records what a later client can and cannot supply, measured rather than assumed.** Sampling 400 real paths from each top-level directory against a Legion root: `item` 99.5%, `world` 97.2%, `creature` 96.8%, and `dbfilesclient` 0%. Three hard stops behind that - not one of the 245 DBC tables exists in any form, the terrain is split across `_tex0` and `_obj0` files this client's loader does not read and is post-Cataclysm geography underneath, and sound was re-encoded and re-pathed at 5% coverage. The art coverage is high enough to suggest a later installation could furnish a whole client, and it cannot
- **The frame can be attributed by switching passes off, one at a time.** MoltenVK resolves every GPU timestamp inside one render pass to the same clock, so an in-pass breakdown reads as the first mark absorbing the whole scene and the rest costing two microseconds - a table that had terrain at 48.81ms and was measuring nothing. `WOWEE_PASS_ABLATION` turns each pass off for a few seconds with a baseline at both ends, reports what each was worth, and refuses to dress the result up as a measurement when the world moved more than the passes did

### Fixed
- **Riding a zeppelin took you nowhere it was going.** A transport with no route of its own is handed another's so it does not sit still, and the Undercity zeppelin flew that borrowed route under client animation while the server flew the real one - so it played both journeys at once and read as two hulls. It is server-driven now, and the table that handed five WotLK zeppelins two Cataclysm transports' paths is gone; none of them appears in TransportAnimation.dbc at all. Their real route is a taxi path, which used to be sliced per map and timed separately, giving every continent its own clock: the tower circuit was flown out and then retraced node by node, so the hull departed and came straight back to arrive again. A route is one journey with one clock now, each map taking a view of the same cycle, and the hull is hidden and unboardable over the half of it spent on the other continent. Boarding also refused a zeppelin outright - the deck sits 17 yards below a gondola's origin and the test wanted it above
- **Northrend's ground broke into hard-edged facets and streaks.** The terrain's derivative-based normal mapping multiplied a luminance step by `cross(norm, dpdy)`, which is as long as a pixel is wide in world space - a centimetre indoors and tens of yards looking out across a snowfield, where a step of 0.02 became a perturbation many times longer than the unit normal it was subtracted from. `dFdx` is constant across a planar triangle, which is why it read as facets rather than noise, and snow shows it worst because it has no detail to enhance and only sampling noise to amplify. The tangents are normalised now and the tilt is capped
- **The terrain texture cache only ever grew.** Entries carried a `lastUse` counter nothing read, so the first tile to reach the budget condemned every tile after it to white ground, permanently, and the complaint stopped after three lines. Eviction is least-recently-used and skips anything a live chunk points at. The per-chunk alpha maps were leaking into the same cache under keys nothing looks up again - `ownedAlphaTextures` was meant to collect them and was never filled by anything
- **The Grom'gol bonfire stood four times the height of the huts behind it.** Its flame is drawn on cards over a black backing with both materials marked opaque, so the backing rendered as a solid rectangle around the fire. A forge's flame cards already had the treatment for this; fires get it now, and a flame card fades out over the last of its own height. `OrcBonFire` was not classified as a fire at all: the test wanted "bonfire" delimited, and WoW's model names run their words together, so 19 of the 37 fires in the data failed it. `classifyAmbientEmitter` had its own copy of that test and the two had drifted
- **The hearthstone tooltip said where it would send you and left the name out.** Spell.dbc reads "Returns you to $z.", and every token the formatter could not resolve was dropped along with the fact the line exists to carry
- **Walking into Orgrimmar put you inside the hillside.** A tunnel seam took the WMO floor whatever it was, which is right at a mouth where the heightfield at your feet is the hill over the tunnel, and wrong where a ramp merely passes under the ground beside it - Orgrimmar's runs 1.3 yards below, so a player standing on that ground was pulled down onto it. Decided by where the player is standing now, not by the gap between the two surfaces
- **A spell trail or a totem's ribbon drew as one tall thin sliver.** The strip was widened along a fixed world Z, which is only right for a trail travelling horizontally; a flame licks upward, so its spine ran along the very axis the quad was being widened on and every edge collapsed onto it. The side vector comes from the trail's own direction and the line of sight now, and the width is scaled by the instance
- **The game menu's tooltip overlapped its own text, spilled outside its backdrop, moved between two positions and hung below the screen.** Its rows were measured at one wrap width and drawn at another, a line's height defaulted to one row whatever it wrapped to, and the pass that decided how tall it was ran before FrameXML had finished adding to it. Shift-hovering it also raised bag comparison tooltips
- **Tree stumps swayed in the wind.** A stump, a log and a fallen trunk are timber by nature and foliage by name

### Changed
- **The frame is about a fifth shorter.** 19.7ms to 15.5ms, and now balanced between CPU and GPU rather than waiting on one. The largest single piece was the interface: of 28018 widgets the layout pass walked every frame, 666 were visible, and placing a hidden frame's descendants is arithmetic for something neither drawn nor measured against. Labels and textures are sized in one pass over the tree rather than two, the shadow pass groups its casters by model instead of walking the world twice, particles are written straight into the vertex buffer rather than through nine `push_back`s each, the terrain's seam blur fades out with distance and skips layers that were never painted, and a front-to-back sort that cost a hash map and two index vectors per frame over 32000 entries - and measured flat - was taken out again
- **Spotlights and light beams fade into haze instead of ending at a polygon edge.** A beam drawn as geometry stops where its mesh does, so the zeppelin's searchlight cut a straight bright line across the sky. The card border and the cone silhouette are faded, both frayed with a world-anchored noise field so the mist stays put while the beam sweeps through it, and the sweep plays forward and back rather than looping - on a second clock that applies only to the bones the beam is skinned to and their ancestors, since reversing the whole timeline turned the propeller backwards
- **Clicking the mount you are riding dismounts instead of re-summoning it.** Both routes to a mount stopped at the same test - is this the spell that put me here - and compared against what the client had worked out when the mount appeared, which with no cast of the player's own to point at is whichever indefinite aura the scan saw last, as easily a racial or a tracking buff. On a mismatch it dismounted and fell through to the cast, which put the player straight back on, so the button looked like it did nothing. Both now ask whether the player is carrying that spell's aura, which is the same question with an answer
## [v3.1.23] - 2026-09-11

### Added
- **Textures can be upscaled from the client you extracted, and the result loads as blocks rather than as raw pixels.** `tools/upscale_textures.py` decodes each BLP, upscales it and writes a `.dds` sidecar beside it, which AssetManager reads in preference to the original. Real-ESRGAN on its painted-art model where it is installed and Pillow's Lanczos where it is not - the photo model invents film grain and pulls a sheet 2.7% down in luma, which across a zone is a change of hour rather than of resolution. The selection is by model rather than by filename: each M2's own texture list is read and taken whole, so a trunk sheet named Bark03.blp comes along with the tree that uses it, while a sheet more than eight models draw is left alone because upscaling one of those changes it for every creature that draws it too. Alpha is treated as coverage and restored after the resize and on every mip level the sidecar carries, so a canopy is neither thicker nor thinner than it was painted, near or far; colour is dilated into the transparent texels first, where DXT keeps its black garbage. A 1024-square sheet costs 1.3 MB of video memory as DXT5 against 5.3 MB as RGBA8 - sixteen times the texels for sixteen times the memory, instead of sixty-four
- **Art can be borrowed from a later World of Warcraft client you own.** Cataclysm re-authored the trees the classic zones still use and left them at the same paths: Stranglethorn's canopy is 156 vertices of crossed planes in 3.3.5 and 897 vertices of leaf cards in 4.3.4, over a 512-square leaf atlas rather than a 256-square painted sheet. `asset_extract` reads a 4.3.4 client (`--expansion cata`, detected from its archive set, with the `wow-update-base` archives applied in build order), `--include` keeps an extraction to one zone rather than a whole client, and `tools/asset_pack_from_client.py` builds a pack from the result - walking each model for its skins, its animations and every texture its header names, dropping one whose base texture is in neither the pack nor the target, and refusing a character model that replaces one the target already has. `docs/upgraded-assets.md` is the whole of it, including what cannot be borrowed: Warlords onwards is CASC, Legion's models are MD21, and player character models do not survive a swap from any client at all
- **`mpq_build` packs a directory of loose files back into an MPQ.** The reverse of `asset_extract`, for what a directory cannot do: handing the same art to a client that only reads archives, or keeping an overlay as one file with its paths intact

### Fixed
- **The guild bank filled guild chat.** SMSG_GUILD_EVENT's types run past the thirteen the client knew, and 14 to 19 are the bank's - broadcast to every member each time anyone touches it. Unhandled, they fell to a branch that put the raw type and its first string into guild chat, so an active bank read as a wall of "Guild event 17: 000000000051451B". That string is the balance, written as sixteen hex digits; it now updates what GetGuildBankMoney answers, and the rest fire the events the bank panel actually listens for
- **Stormwind was cast in orange, and looked like Durotar.** LightIntBand's channel 0 was being read into the scene ambient, and channel 0 is not the ambient: Stormwind's is (255,136,0) at noon and Durotar's (255,204,148), and an ambient multiplies every surface. The sky settles which channel is which - channels 2 to 5 at Stormwind noon are (0,31,73), (58,162,207), (153,220,245), (175,218,224), a deep blue overhead paling toward the horizon - and by that measure channel 0 is the sunlight, channel 1 the ambient that carries each zone's own cast, and channel 7 the fog. The fog had been reading channel 6, the smog layer above it, which is the flat grey the blend toward the sky colour was written to work around
- **Leaf edges were a hard in-or-out, and doodads popped rather than faded.** Every cutout batch was drawn through the opaque pipeline, which blends nothing and has no alpha-to-coverage, so the fragment shader's sharpened coverage alpha and the per-instance distance fade were both computed and thrown away. Cutouts have a pipeline of their own now, and the fade is dithered through the ordered matrix that was already in the shader and unused. The canopy's milkiness went with it: the fix for DXT's black fringe ran on every texel below full alpha and mixed it toward a blurred sixteen-pixel average in proportion, so a leaf texel at half alpha came back sixty percent flat average
- **A swimmer could cross into a hillside, and leaving the water there dropped them through the world.** The swept collision a swimmer gets knows WMO walls and doodads; a shoreline is neither, and the heightmap was consulted only downward, for a floor to float above. Nor did the floor probe recover it - it accepts a surface only at or just above the feet, so a cliff face ahead is discarded rather than pushing back. Terrain is swept horizontally now, against the feet plus the clearance the float gives them, so a beach shelving up underneath stays passable and a cliff does not
- **A pack could replace a file but not add one.** The override directory was only consulted through the manifest entry a file superseded, and an addition has none - Cataclysm's leaf atlas arrives under a name 3.3.5 never had. The model was reachable while its own texture was not, and it rendered white

### Changed
- **Foliage shading, in three smaller places.** The canopy's ambient occlusion was keyed to a hardcoded eighteen yards, so it darkened the trunk of anything taller and the whole of anything shorter; it follows the plant's own height now. The per-instance tint is halved - a thirty-point spread in brightness made two crowns of the same tree overlapping read as a seam down the middle - and the mip-alpha boost is gentler, since coverage carries what it was compensating for

## [v3.1.22] - 2026-09-06

### Fixed
- **A window on a Retina display rendered the world into a quarter of its pixels and let the display stretch it back out.** A window is placed in points and a surface is made of pixels, and on a Retina panel those are not the same number - this machine is 3024x1964 pixels and 1512x982 points. The first swapchain already asked SDL for the drawable size, but every rebuild after it passed the window size instead, so the client rendered into 1512x982 on every edge and every glyph with no setting that said so. `SDL_WINDOW_ALLOW_HIGHDPI` is set on Apple, the drawable size is carried beside the window size and refreshed with it, and the renderer, the loading screen and the Android resume all ask for pixels now; the interface still works in points, told the scale between the two by ImGui's own SDL backend
- **Choosing a resolution bigger than the desktop had room for looked like it changed nothing, and said nothing about why.** A window cannot be sized past its display's usable bounds, so on a laptop whose desktop is 1728x1117 points, asking for 1920x1080 or for 2560x1440 both gave the same clamped window while the settings panel wrote down the number it had asked for rather than the one it got - so the dropdown named a size the window never had, and every larger entry looked like it did nothing. The size actually granted is now what gets stored and what the dropdown shows, and a request that could not be honoured says so, with both numbers and the space available
- **macOS reset the upscaling mode to Off on every launch, and the next save then wrote that Off back over whatever had been chosen.** Startup forced the mode off on this platform on the assumption that FidelityFX needs its own runtime; FSR 1 is a shader of this client's own and FSR 3 falls back to a compute path without it, so the control worked for the session and reverted at the next start regardless. Only frame generation genuinely needs AMD's runtime, so that alone is still cleared here, and a device that cannot carry FSR 3 at all is refused with the features it wanted named
- **Ground clutter and the effects volume sliders barely responded, and choosing 8x anti-aliasing on Apple silicon looked like a dropdown that did nothing.** Moving the two sliders into the settings schema crossed a bridge built for a fraction - 0 to 1.5 for ground clutter, 0 to 1 for the effects volume - while their fields held 0 to 150 and 0 to 100, so a slider read back 0.7 and the field then multiplied that by a hundred and clamped it, leaving the control sitting near zero and doing nothing useful; both now carry their real units all the way through. Anti-aliasing is drawn from whatever mode the GPU actually granted - Apple silicon stops at 4x - rather than the mode that was asked for, and a clamp now says so
- **A chat setting changed from the settings panel - auto-joining trade or LFG chat, or a speech-bubble switch - could silently revert after a restart.** The write path shared by every chat-panel row returned before telling the CVar store a value had changed, so the control worked for the rest of the session and the saved value never moved with it. It now notifies the store the same way every other settings row does
- **A bag picked up from a slot inside the bank could not be dropped into a bank bag slot.** The check behind every "put this in a bag" button recognised the backpack, the four worn bags and the paperdoll and answered no to everything else, so a bag out of the bank fell through to reopening whatever already sat in the target slot instead of moving there. The bank's own squares and its bag slots are recognised now, the same way the backpack and worn bags already were

### Changed
- **The game's own Video panel and this client's settings window no longer show two versions of the same graphics controls.** The Effects page - view distance, ground clutter and its distance, particle density, weather, object detail and texture filtering - and the multisampling dropdown beside it are retired; everything they carried is a row on this client's own Graphics page or a new Detail page instead, each still bound to the CVar its old control wrote, so an addon or macro reading it sees the same value. Brightness joins Display in place of the game's own Gamma slider, which reaches the same number on another scale
- **The game's own Sound panel is retired too.** Master volume, mute and the effects-volume scale - previously written out by hand as a second, differently-worded copy of the same value - are schema rows now, alongside six switches with no equivalent here before: background playback, music, ambience, gapless music, character speech and spoken refusals. They split across a Sound page and a new Sound Effects page, since nine sliders and a switch do not fit in two columns beside the rest, and each switch is bound to the CVar the audio code actually reads from the store, asking for a re-apply when it changes. Mouse sensitivity, the minimap clock and friendly nameplates move to Camera, Minimap and Combat & HUD, dropping the duplicate the game's own Mouse panel offered as both sensitivity and look speed
- **The game's Camera, Mouse and Action Bars pages are retired.** The three settings on them that nothing else already showed - maximum camera distance, speech bubbles with their party option, and the secure ability toggle - move to Camera, Chat and Gameplay; everything else on those pages either duplicated a row elsewhere or wrote a CVar nothing reads
- **Thirteen more of the game's own Interface pages are retired: Controls, Combat, Display, Objectives, Social, Names, Combat Text, Status Text, Unit Frames, Buffs, Features, Help and Languages.** Every control on them that this client or its FrameXML actually reads is now a row on one of ten pages - Interface, Minimap, Action Bars, HUD, Combat, Names, Combat Text, Unit Frames, Chat and Gameplay - bound to the same CVar the old control wrote. Modifier-key bindings for self-cast, focus-cast and auto-loot are saved for the first time; they never were before. Not carried forward: the movable world map and the locale list, which this client's own map and single-locale build never read
- **Selling junk and repairing automatically say what they actually do.** Which items are sold, that there is no prompt or undo, that repairs are paid from your own coin rather than the guild bank, and that an unaffordable bill repairs nothing

## [v3.1.21] - 2026-09-05

### Added
- **A lost device says which operation first saw it, where each queue had got to, and what address it died on.** Two logs from one reporter ended at the frame's own submit answering `VK_ERROR_DEVICE_LOST`, one stage after a synchronous upload batch whose fence wait was never checked, and neither could say which of the dozen submissions before it actually died. Every wait and submit in the upload paths and the world-entry idle now reports the first loss by name. `VK_EXT_device_fault` adds the driver's description and whether the fault was an invalid read, write or execute and at what address; `VK_NV_device_diagnostic_checkpoints` adds the last pass each queue reached, under the same labels the timing marks use. Robust buffer access is on by default, so a buffer read past its range returns zeros rather than a page fault - the one device loss this client has ever pinned down was exactly that read. `WOWEE_VK_NO_ROBUST_BUFFERS=1` turns it off and `WOWEE_VK_SYNC_UPLOAD_ON_GRAPHICS=1` moves the synchronous upload batches off the second queue, which MoltenVK never offers and every desktop driver does, so the two can be told apart from a log

### Fixed
- **FXAA blurred everything and smoothed nothing.** The pass had the shape of FXAA and two of its numbers wrong. Its end-of-edge search compared each sample against the centre pixel minus the average of its neighbours - a signed contrast, near zero - where the reference subtracts the luma midway between the pixel and the neighbour across the edge, so the search ended on its first step almost everywhere; and the blend it then applied was `dst/span` where the reference has `0.5 - dst/span`, so the middle of every edge got the full half-pixel blend and the stair-steps at the ends got none. A faithful port of FXAA 3.11 quality preset 12, with the reference's own thresholds
- **Turning on FSR 3 switched multisampling off, silently, and never switched it back.** The temporal upscaler rendered into a single-sampled target and blocked MSAA while it was on; the panel greyed the control out, and turning the upscaler off left MSAA at 1x until the slider was touched again. Its scene target now has the layout FSR 1 and FXAA already had - multisampled colour and depth resolved by the render pass - and every pass that read the depth reads the resolve. Only a device with no depth resolve still has to choose, and says so in the log; the settings panel re-asserts the saved choice whenever the upscaling mode changes. FXAA had a refusal of its own, at info level, whenever MSAA was active, so its switch appeared to do nothing; that is gone too
- **The minimap and the swim spray vanished under MSAA with FXAA.** The choice that sends both into the single-sample water pass was made during the anti-aliasing rebuild, before the FXAA scene target existed; the target then moved the water back into the scene pass and nothing re-evaluated the choice, so both were drawn nowhere. Re-decided every frame once the post-process target is settled, and the pipelines rebuilt only when it moves
- **Shadows were filtered and biased for a 4096 map whatever the quality level built.** All four lighting shaders held the shadow texel as a constant, and the slider produces 512, 1024, 2048 or 4096 maps: at 512 the 3x3 filter's taps landed inside one texel, so shadow edges were hard and aliased, and the bias shrank eightfold, so acne came back. The renderer hands the real texel size in
- **Relief on walls and armour sparkled at distance.** Parallax occlusion sampled its height map with an implicit mip level inside a loop whose length differs from one pixel to the next, where derivatives are undefined; the level chosen was noise, and drivers fell back to a gradient fetch per sample. The level is chosen once from the undisplaced UV, and the albedo and normal map are read with the authored UV's gradients after displacement
- **Hills had no shape at low sun.** Terrain diffuse took `abs()` of the light angle with a floor of 0.2, so a slope turned from the sun was lit as one turned toward it. Lambert now, as every other surface has it, with the ambient term keeping the shaded side from black
- **Water speckled at night.** Whether the refraction capture held a frame was inferred per pixel from the captured colour being brighter than 0.003, so every dark pixel in the scene flipped that pixel of water onto the no-refraction path. The renderer says whether the capture exists, as a push constant

### Changed
- **Ultra no longer turns FXAA on.** Over 8x MSAA there is nothing left for it to find and its sub-pixel filter only softened the resolve
- **With FSR 3 and FXAA both on, the frame is upscaled, then sharpened, then smoothed.** FXAA used to stand in for the RCAS sharpening pass with a weak unsharp mask of its own, which gave up the distant detail the temporal upscaler is for. RCAS now sharpens into FXAA's own full-resolution scene image, idle while the upscaler owns the scene, and FXAA reads that
- **The sky is drawn after the ground.** Every sky layer sits on the far plane and depth-tests, so the clouds' noise is skipped on every pixel a hill covers, which outdoors is most of them; the sun, the stars and the sky model needed moving to the far plane for it, and the celestial pipeline tests depth instead of always drawing, which is also what keeps the sun behind a mountain. Only the terrain goes ahead of the sky: buildings carry blended windows and doodads carry leaves, and blended pixels leave no depth for the sky to test against
- **Less work per pixel where it bought nothing.** Water skips its shoreline foam - five cellular fields - past the depth where its mask is already zero, which was the whole lake; sparkle past its fade, crest foam off the crest. Cloud warp, erosion and cirrus run 4, 3 and 3 octaves rather than 5. The local light loop rejects a light on squared distance before the square root and divide. Terrain's seam blur is four half-texel taps rather than nine
- **Buildings keep more of the shading the artists painted.** Vertex colour floors drop from 0.35 to the map's own ambient indoors and from 0.5 to 0.25 outdoors
- **Every setting says what it does on screen and what it costs.** Labels name the effect with the term of art in brackets - "Anti-aliasing (MSAA)" not "Multisampling", "Camera follow speed" not "Camera stiffness", "Render resolution" not "FSR quality" - and every tooltip opens with what changes in the picture or the sound and follows with the cost, in yards, degrees, pixels and percent of design. The nine empty ones on the sound and chat rows are filled in. The client's own window draws the grass controls from the schema now, so both panels explain them the same way and the sliders grey out while grass is off; whole-number sliders show whole numbers; ground clutter and resolution have tooltips of their own
- **The compiled WMO fragment shader is tracked with the other fallbacks.** It was the one never checked in, so a build without `glslc` had no WMO shader at all

## [v3.1.20] - 2026-09-05

### Added
- **A soundtrack, and two more tracks in the world.** The client's own music - the login theme, the track taverns open on, and the zone rotations - is released as an album, and the README links it. Every track in `assets/Original Music/` is re-encoded from its master rather than from the lossy export it was mixed down to, carrying a title and an artist and nothing else. Two new pieces join the rotations: an Ironforge intro and a second Stormwind theme on guitar
- **Ultra grows grass.** The graphics presets gained the four grass columns, so the preset is one fact rather than a setting the login screen and the settings panel each had their own opinion about. Low, Medium and High leave it off. Every preset states every value it owns, which is what keeps a drop from Ultra from leaving something behind

### Fixed
- **A zone with nothing alive in it.** The guard against a corrupted near-origin position was a thousand units square on map 0, and that is not the origin - Hillsbrad sits inside it. Standing in Southshore every heartbeat was refused, so the server went on believing the player was wherever they had been before and streamed that place's creatures instead of this one's; the log said `No UNIT entities in range at all`. The test is ten units on each axis, height included, in one predicate the five paths that ask it now share. Alterac and the rest of Hillsbrad were the same box
- **A swimmer could pass through the world and stay under it.** The swim floor only accepted a surface at or just above the feet, deliberately, so that a dive can pass beneath a dock. Terrain has no underside: once the feet were below the heightmap its sample sat far above them, the guard dropped it, and nothing was left to push back. A structure floor beneath the feet still owns the vertical, so a cave that genuinely sits below the heightmap swims as it did
- **A creature's portrait held the top of its head.** The face was found at 82% of the bind-pose height, which assumes the pose a model stands in is the pose it is drawn in. A gnoll is 2.04 tall in bind pose and hunches when animated, so the guess aimed at 1.67 while the camera the artist placed in the model looks at 0.96. That camera is used where a model carries one - its type was read and thrown away, leaving no way to tell it from the character-sheet one - and backed off along its own axis, because the artist framed a still pose and an idle needs room to move in
- **A heal or a buff aimed at a neutral creature was refused instead of falling back to the caster.** Auto self-cast asked whether the target was hostile, and a faction can be neither hostile nor friendly - 127 of the 841 templates are neither, which is most wildlife. A boar answered "not hostile", held the cast, and the server refused it as an invalid target, so the spell worked against a gnoll and not against a lion. Friendliness is its own question now, asked in both directions, and anything that is not positively friendly leaves the spell on the caster
- **A flight cost was drawn across the name of the place it was for.** `GameTooltipTextLeft<n>` is a real region and FrameXML anchors to it by name - `SetTooltipMoney` hangs the coin frame off the line it just added - but a tooltip's lines are text in a list here and drawn from there, so those regions held nothing, sized to nothing, and the template's own chain collapsed the whole column into the top of the tooltip two units apart. Each line's region is given the box its line occupies. Every money line was affected: a vendor price, mail and its COD, a repair bill, a quest's reward
- **Taverns open on this project's own tavern track.** The copied Blizzard recording it stood beside is gone from the repository. The rotation falls back to the track it replaces when the file is absent, and the original-soundtrack setting drops it exactly as it drops zone music

### Changed
- **A log opens by saying which build, platform and GPU wrote it.** A log sent in after a crash is filtered to warnings and errors; the version was never written down at all and the adapter was named at info, so every report of a lost device arrived without saying which build or driver lost it - and a device loss on a version predating the fix for that loss reads exactly like a new one. The driver version goes with it, decoded per vendor, NVIDIA packing theirs differently from Vulkan's own layout
- **The refusal to cast while moving says which check made it, and on what.** The server answers `SPELL_FAILED_MOVING` in the same words as this client's own test, so a player standing still and told otherwise could not tell which had spoken. The client's names the movement flags behind it

## [v3.1.19] - 2026-09-03

### Added
- **Cloth hung on a wall moves in the air.** A banner, a flag, a tapestry is held at its bar and free at the hem, which is the opposite taper to a plant - so the wind this client already had, which weights a vertex by its height above the base, would have held the hem still and swung the bar. Hanging cloth gets a mode of its own, weighted by the drop below the top edge, which also leaves the pole or bar in the same model still. A slow sway with a smaller ripple across it, phased from where the cloth hangs so two banners on one gate are not in step, and the throw is a twentieth of the cloth's own drop: indoors a banner breathes rather than flaps. Stormwind's gate banners are not doodads at all - the city's WMO carries `VALLEYGATE\STORMWINDBANNER01` as one of its own materials - so the batch that draws cloth is measured as it is built and the building's shader sways it the same way. The motion is one-way against the wall: the whole perpendicular component is removed and a third given back outward only, so the half-cycle that would have pushed the cloth through the masonry does nothing
- **An object lights up while the button is down on it.** A game object is used rather than selected, so nothing said the press had landed: a unit has its circle and its frame, an object had only a cursor, and a cursor does not change when the button goes down. The instance data carries a highlight per instance - in what was padding, so the entry is the same 96 bytes - and the model is lifted by it while pressed
- **The cursor over an object says what it is for, and its name says what it is.** A chest gets the loot hand, a mailbox the letter, a quest object the exclamation, a fishing bobber the rod, and everything else the hand with the gear, from the GameObjectType the query response already carries. Scenery is named too: Stormwind's signposts are generic objects that nothing uses in WoW either, and reading "Mage Quarter" off one is the whole point of a sign

### Fixed
- **Sitting in a chair put the character on top of it.** `SMSG_STANDSTATE_UPDATE` runs one callback and two were registered; the one built later won, so the camera controller never learned the character was seated and the chair stayed a floor under them. Both flags come from the one number now. The grounding also stands down entirely while seated - the server placed the character, and re-placing them from the geometry underneath is what put them in the air - with the floor still sampled upward-only, so a seat that ends up under the ground is lifted rather than fallen through
- **A game object was targeted rather than used.** Clicking a door made the door the target: a selection circle on the floor around it and `CMSG_SET_SELECTION` sent for a guid that is not a unit. WoW selects units, players and corpses; a door, a mailbox or a chest is used, and a left click on one is that use. Refused in `isSelectableUnit`, so every way in is covered - the click, tab, `/target`, a macro - and dynamic objects go with it
- **The click landed on scenery beside the player rather than what was aimed at.** Every object's pick sphere was inflated to a minimum of two and a half yards, so a mug wore the same sphere a forge does and the ray entered it on the way to whatever was being pointed at. Sized from the object's own bounds now, and ranked by how near the centre the ray passes as a fraction of that size rather than by which centre is nearest
- **Deadmines' doors were shut, swinging, and shut again while the player walked through them.** The state a game object is in arrives in its create block as surely as in an update and only the update path read it, so every door came into view closed whatever the server had it at; and a one-shot animation ended by returning to the idle sequence, which for a door is the closed pose. Both paths read the state now, a state that arrives before the model is kept and applied when it spawns, and an instance can hold its last frame
- **Signs could not be read.** Stormwind's are GameObjectType 5, generic scenery, which the picker refused outright - no cursor, no name, no click. They are named on hover now, in a field kept apart from what a click can act on. Objects that do carry a page - type 9, and a GOOBER with one - are read by the client rather than waiting for `SMSG_GAMEOBJECT_PAGETEXT`, which the server does not send for a sign, and a click that arrives before the object's metadata is answered when it lands
- **The mail body was dark brown text on black.** The mail font is chosen to sit on parchment and `GetInboxText` answered nothing for the letterhead, so there was no parchment. The letter carries its stationery id and `Stationery.dbc` names the art; Send Mail had the same black box, having named its stationery "Default", which reaches no file
- **A guild joined mid-session was invisible to this client.** Membership was read from two records built at login, so a player who accepted an invite was still guildless until they logged out and the social window's guild tab had nothing to draw. The player's own `PLAYER_GUILDID` field and the arrival of a roster are read now, accepting an invite asks for that roster, and the guild vault opens when the vault answers rather than when it is asked - so a refusal leaves nothing on screen instead of an empty vault
- **The bank opened inside the carried-bag window.** It is FrameXML's bank now, whole, and the combined window is the carried bags and the keyring; the calls that name a bag route by container id, so a bank bag goes back to the interface - which is what `BankFrame_OnHide` needs when it calls `CloseBankBagFrames`
- **A trade skill tooltip described the wrong recipe.** `SetTradeSkillItem` subscripted the recipe list with the index FrameXML passes, and that is a drawn-row index: the panel groups recipes under subclass headings, counts those headings as rows, and filters what is left. "Enchant Bracer - Lesser Spirit" was described as "Enchant Bracer - Minor Deflection", three rows further down
- **A corner of the target's portrait sat outside its ring.** Every portrait the interface draws is a circular image with transparent corners and the art around one covers a circle; a live render is a square, so its corners landed wherever that art is thin. A claimed unit portrait in a square rect is drawn as a disc now, which leaves `MicroButtonPortrait` the cropped rectangle it is meant to be
- **What was typed ran underneath the chat label.** `ChatEdit_UpdateHeader` insets the box by fifteen plus the header's width, and a label sized by its own text is measured once a frame - so the width read in the same breath as the text was written was the previous text's, and every category got the same inset. A stale auto-sized label measures itself when asked
- **An empty bag slot carried the last item's tooltip**, the window having raised the tooltip for every slot the pointer crossed while `SetBagItem` answers false for an empty one without clearing what is already there
- **A click meant to select turned the camera.** The camera armed on the length of the path the cursor took against a flat five pixels, while the click that targets measured the straight line from press to release against a threshold scaled to the window. A trackpad click wanders a few pixels and comes back, which cleared the first and not the second

## [v3.1.18] - 2026-09-02

### Added
- **Quest objectives are drawn on the world map, and the selected quest's area is shaded.** Every marker on both maps sat behind `isQuestShownOnMap`, a per-quest opt-in whose only writer was a checkbox in this client's own quest tracker - and that tracker was handed to FrameXML in August, so since then the set could only be cleared: three readers, no writer, and no objective drawn since. The world map now shows the points of the quests in the log and the minimap those being tracked. The shaded areas came back the same way: `SMSG_QUEST_POI_QUERY_RESPONSE` carries an outline per objective and only its centroid was kept, so the shape was discarded as it arrived, and `WorldMapBlobFrame:DrawQuestBlob` was a no-op. The outlines are filled by ear clipping rather than `AddConvexPolyFilled`, because a blob that follows a valley or wraps a lake is concave and a convex fill of one covers ground the objective is not on
- **About WoWee, in the menu Escape opens.** The version the build was cut from, the author, and the repository, with a button that opens it in the browser - the same opener a chat link uses, which refuses anything but plain http(s) of safe ASCII and never goes through a shell. The client already had all three on a panel the game menu has no button for
- **The cast bar says what is being cast**, named under the bar rather than left as an anonymous filling rectangle
- **A colour picker with a wheel in it.** The wheel and the value bar were empty boxes; the wheel is drawn as one triangle fan at full brightness rather than a grid of cells, so it has no seams in it, and the chat window's Background row shows a wheel rather than a swatch of the colour it is about to change - a black swatch on a black background says nothing about what clicking it does
- **The combined bag window remembers where it was put, and the minimap its zoom**, both written as they change rather than at exit

### Fixed
- **The ground textures did not line up, in a grid across the whole world.** A chunk's alpha map is stored 64 wide and only 63 of those are painted: the file's last row and column carry whatever was left there, and this client read them as data. The strip is on two of the four sides, so the boundary between two chunks was a hard line. The first attempt at this landed in one of three copies of the MCAL decoder and the ground was unchanged; the mesh builder has no copy now, and `tools/format_knowledge_check.py` is what keeps it that way
- **Duskwood's border was in the wrong place, so the time of day and the zone name changed where they should not.** `getTileBounds` named its outputs for one axis and computed them from the other. Every other caller verified its guess against the chunk it found and so survived the crossed axes; `getAreaIdAt` did not, and the area id is what decides which zone the player is standing in
- **The quest tracker said "3/5 creatures slain" without saying which creature**, and named an item by its number until the item answered. The name is asked for and the tracker is told when it arrives. Multi-line entries were also drawn over each other, and a quest with no completion text of its own claimed to be complete - it falls back to the quest's own objectives now, and never asserts completion the server has not
- **The map's quest list died on a Lua error every time it updated.** `WorldMapFrame` numbers its POI buttons from `QuestPOIGetQuestIDByVisibleIndex` and assumes the real client's order - completed quests first, so both button sequences run from 1 - and this client answered in the server's order. `QuestPOI_HideButtons` then walked onto a name nothing had created, and the error took the rest of the update with it: no quest list, no objectives
- **Money in a full bag could not be looted, and an unresolved item was a number.** The coin was cleared when the request was sent rather than when the server said it was gone, so a refused loot left the client believing the money was taken. The loot window is told when an item's name arrives
- **Every addon's saved variables were overwritten with an empty table at exit.** The fallback that answers an unknown global with a stand-in returned a *table*, and the writer walked what it was handed - so `Settings = {}` went over each addon's file on the way out. It writes what is actually loaded now
- **Targeting yourself showed you undressed.** The equipment resolver answered for every player except the one asking
- **A click meant to select a target turned the camera instead**, which is what a trackpad does to a client that measures a click two different ways: the camera armed on the length of the path the cursor took, against a flat five pixels, while the click that targets measured the straight line from press to release against a threshold scaled to the window. A trackpad click wanders a few pixels and comes back, which clears the first and not the second. Both read one number now and measure the same line
- **Mail was dark brown text on black.** The mail font is chosen to sit on parchment and `GetInboxText` answered nothing for the letterhead, on the reasoning that an empty background beats a wrong one - so there was no parchment. The letter carries its stationery id and `Stationery.dbc` names the art for it; Send Mail had the same black box, having named its stationery "Default", which reaches no file
- **The chat input box was a different size from the window above it** and did not line up with it, and the script that keeps it visible did not parse
- **A font object's justification did not reach the label that inherits it**, so text set to sit at one edge of its box was drawn at another, and text was measured in units the box was not - a frame's own scale reached the measurement and not the rect
- **The same instance was called two different things depending on which line printed it.** "25 Normal" in the shared name, "25-Man" in the calendar and the lockout table, "25-Man Normal" in chat - five call sites that each wrote the four difficulty names out. The eight raid marker names were in three places under two spellings. Both are named once now, and `tools/duplicate_table_check.py` reports a table that was respelled rather than reading it as three unrelated ones
- **The editor did not link on Linux.** It keeps its own source list, which had no entry for the alpha decoder the terrain mesh had started calling
- **Diagnostics repeated for as long as their condition held.** A rate limit bounds how often a line is written and not how many times: a player standing on a spot with no floor under it wrote the same three coordinates once a second for as long as they stood there, and a held mouse button answered "hit nothing" 27 times in a minute of play. Each of those is said once per distinct thing now - per place, per answer, per phase - and `tools/timed_log_check.py` is the scan that finds a log line whose only bound is a clock
- **The minimap's sub-renderers were left looking at the previous world's map**, and a tooltip kept its owner when hidden, so the item comparison it belonged to stayed on screen

## [v3.1.17] - 2026-09-01

### Added
- **The chat input box can stay on screen, and clicking a box types into it.** WoW keeps the box hidden until a key opens it, which leaves nothing to click and one way in. "Chat box always visible" under Chat > Input is that switch: `GetCVar("chatStyle")` answers from it, and the interface's own Social panel drives the same setting, so the two controls cannot disagree. Clicking an edit box was doing nothing at all - focus was taken by an autoFocus box becoming visible and by `SetFocus` called by name and by nothing else, and `ChatFrameEditBoxTemplate` sets `autoFocus="false"` - so the box would have sat there permanently visible and permanently inert
- **The input box wears the chat window's background.** Blizzard's box is a pill of its own art, drawn for a box that appears for a line and goes away; kept on screen under the window it read as a differently-coloured shape that did not belong to it. It takes the window's texture, vertex colour and alpha, read off `ChatFrame1Background` rather than copied, so recolouring the window in the chat options moves the box with it
- **An edit box takes a paste, and copies what is in it.** The modifier was read at the window and thrown away one line into the dispatch, so pasting a web address into chat had to be typed out by hand. Command counts as control, because on a Mac that is the copy-and-paste modifier every other program uses
- **A link in chat says it can be clicked.** The pointer becomes a hand over one, tested against the same rects the click is resolved against - so it cannot promise a link that clicking would miss
- **`/raidinfo` prints the lockouts it asked for**, with the instances named out of Map.dbc rather than numbered. Its reply handler stored them and printed nothing, so a command whose help text is "Show raid instance lockouts" showed none
- **The Dungeon Finder eye is on the minimap while queued**, animated as the interface animates it, and the random battleground's rewards box says what it pays

### Fixed
- **A dungeon finder group had no party frames.** `SMSG_GROUP_LIST` carries members-minus-the-player and then that many entries, and the count was read one byte late: the finder's five extra bytes were read as six, on a guess that a seventh field "may or may not" be there, tested as "is more than thirteen bytes left" - which there always is. The member count came out of the last three bytes of the real count plus the first letter of the first member's name, was clamped to forty, and forty members made of the packet's own bytes reached the party frames. A count no group can have is refused now, with the bytes, rather than clamped and used
- **`GetNumPartyMembers` subtracted the player a second time**, so a pair answered nought - which the interface draws no frames for at all - and a five-man answered three and lost its last member. It also tested `groupType == 0` for "is a party", and group type is a set of flags: a finder group carries the finder's bits and read as neither party nor raid. `GetNumRaidMembers` tested `== 1`, which is the battleground flag - raid is `0x02` - so a raid answered zero and the raid frames never drew. That test appeared in nine places and is one named function now, covering 1.12's numbering and 3.3.5's flags together
- **The dungeon queue dropped on its own.** `SMSG_LFG_UPDATE_PLAYER` was read by guessing whether a body was present from the update type, and its numbers were a version out: 15 is UPDATE_STATUS, the refresh the server sends to restate the queue, and this read it as "left the queue", set the state to none and said so in chat. The packet whose whole job is to confirm the queue was ending it. The state comes from the packet's own flags now; the update type only decides the wording, and an unnamed one says so once rather than deciding anything. `SMSG_LFG_UPDATE_PARTY` was sharing the handler despite carrying a join flag and three more bytes of padding
- **"A group has been found" and then "the proposal failed", one after the other.** The three proposal states were read one place along - nought is the proposal arriving, not the proposal failing - so the packet that offers the group announced a failure and closed the dialog before it was shown, and the packet that means everyone accepted announced the offer
- **The wait estimate was missing rather than wrong.** Every time on `SMSG_LFG_QUEUE_STATUS` is a difference of two server timestamps, and three of them were divided by a thousand: the queue timer read 0:00 for the whole wait and the average came out zero, which the interface prints through `SecondsToTime` as an empty string. The average and the player's own estimate are two different fields and were collapsed into one, and `queuedTime` is a moment the panel subtracts from `GetTime()`, not the duration it was handed. `-1`, the server saying it does not know yet, is kept rather than clamped to zero
- **An instance that declares itself visible was hidden anyway.** A template's `hidden="true"` emitted a `Hide()` and an instance's `hidden="false"` emitted nothing, so the override was dropped: 67 declarations across FrameXML say `hidden="false"`, and every one of them inheriting a hidden template was built hidden. The dungeon finder's eye is one - the frame was there, took the pointer, showed its tooltip, and never drew an eye
- **A buff on somebody else stopped being visible the moment they were targeted.** Auras are kept by guid, which is the only list a party or raid frame can reach, and updates for a unit that happened to be the current target went to the target's own list *instead* - a list emptied when the target changes. A healer watching a party member lost their buffs from the frame as soon as they clicked on them, and a buff cast while they were selected never appeared there at all
- **Loot rolls answered about the wrong item.** The client kept one roll, and a boss puts four up at once; the roll id was the loot slot plus one, which is unique only while a single roll is open. So a window described the roll that came after it, and clicking Need rolled on whichever item was most recent. Every open roll is kept now, each with an id that is never reused. Their windows also fill in when the item arrives: `GroupLootFrame_OnShow` reads the name and icon once, at the instant the roll starts, which is when this client is still asking the server what the item is
- **A chat link could not be clicked.** The link hit test sat inside the block that runs only when the press landed on a widget, and a chat window is click-through by design - so a press over chat text landed on nothing and the whole block was skipped. Links in a tooltip or a quest frame worked, because those frames take the mouse. An item linked in chat also stayed a bare name: `ItemRefTooltip` is filled once by `SetItemRef` and never again, where a hovered item recovers on the tooltip's own update clock
- **Shift-clicking an item did not link it.** The bundled bag window went straight to picking the item up; `HandleModifiedItemClick` is what every item button in the interface asks first. Clicking anything also gave up the keyboard, and `ChatEdit_InsertLink` needs an *active* chat box - so the click that named the item had just deactivated the box it was going into. A click elsewhere leaves the focus where it is now, as the game does
- **Clicking away from the chat box overflowed the C stack.** `ChatEdit_OnEditFocusLost` ends in `ChatEdit_SetDeactivated`, which calls `ClearFocus` - and with the old focus still recorded that came straight back in and fired the same script again, until the stack ran out. The state is current before the handler runs now
- **A tooltip put itself back on screen with the cursor elsewhere.** The owner is what FrameXML tests to decide whether a tooltip is its own, it was set on every hover and cleared by nothing - so once a button had been hovered it owned the tooltip for the session, and `ActionButton_Update` re-showed it on every change. Any button that updates often did it; Execute updates on every change to the target's health. A hidden tooltip belongs to nobody, which is what the real client answers
- **Sitting in the barber's chair left the character standing on it, and the shop had no preview.** `SMSG_STANDSTATE_UPDATE` was parsed, logged, stored in a member and acted on by nobody - the animator has had the chair-sit loops all along. The grounding then stood the character on the chair, because a chair is an M2 with collision whose seat is a metre off the floor and nothing here can tell a seat from a step; it is dropped from the floor candidates while seated. Cycling a style changed a number and nothing else, and the camera stayed where it was: the whole barber shop is a preview, so the selection is shown on the character and the camera rounds to their face while they are in the chair. Both exits put back what they walked in wearing
- **The join button queued for a battleground nobody had selected.** It used the last entry of the list of every battleground instance info had ever been asked for - a list keyed by type and updated in place, so its last entry is whichever was looked at *first*. It also named as the battlemaster whoever was last spoken to, a vendor or a flight master, where the real client sends nought from this panel. The random battleground's rewards box was drawn empty, because every amount it reads answered zero and the panel hides an amount that is zero
- **H opened a titles window this client drew**, under a comment saying H had no keybinding to conflict with - it has had one since the game shipped. It is `TOGGLECHARACTER4`, the Player vs Player panel, where battlegrounds are queued for. The titles window went with it: its only way in was that key, and the character sheet FrameXML draws in every run has a title picker of its own
- **Speech bubbles were drawn over the interface and through walls.** They were ImGui windows, and a window sits above every draw list the interface uses - a bubble covered the auction house, the bags, the map. They also had no line of sight test, so one behind a building said the speaker was in front of it; the nameplates' test is shared now
- **The rings in the auction house.** Armour > Miscellaneous - the subclass every ring in the game is in - offered every slot except the one for rings: the list was written as positions with the slot names in a comment beside them, and the two had drifted a row apart. The lists are written by name now, resolved at compile time. A suffixed item is also named and described with its suffix, where the row and the tooltip were built from the item id alone - and a base "Ring" has no stats at all, which is what "the rings have no stats" was
- **Indoors the camera is held closer.** Twelve units still reached the walls of an ordinary room, so the collision sweep pulled the camera in and let it back out with every step and every turn. The zoom chosen outdoors is given back on the way out
- **The login no longer announces "Requesting raid lockout information".** The interface asks for that at every login to fill the Raid Info panel, so the line described a request nobody made

### Removed
- **The client's Titles window.** See above: one key, and a duplicate of what the character sheet already draws

## [v3.1.16] - 2026-08-31

### Added
- **The bank and the keyring joined the combined bag window, and it replaces the bag windows rather than sitting beside them.** `WoweeAllBags` was one window over the five carried bags; it now holds the inventory, the keyring and the bank, one view at a time, with a Bags/Bank button where its caption used to be. That switch works away from a bank - the client keeps the twenty-eight general slots and the bank bags from the last visit, and only *moving* things needs a banker - and standing at one switches to it and opens the window, since `Update` does nothing while it is shut and a section was being added to a frame nobody could see. Every way into the bags now opens it: `ToggleBackpack`, `ToggleBag`, `ToggleAllBags`, the Open/Close variants and `IsBagOpen` all ask, at the moment they are called, which window the player asked for. Items carry a rarity ring, drawn at 67px on a 37px slot because `UI-ActionButton-Border` is mostly falloff and held to the slot's own bounds it crops to a flat coloured square behind the icon. Slots take a drag as well as a click, which they never had
- **Interface > Bags drives that window.** "Separate bag windows", "Show keyring" and "Bag scale" have been controls wired to nothing since FrameXML took the bags and this client's own bag window went with them. They mean exactly what the combined window does, so it reads them rather than growing a second set of preferences beside them, and the game's own keyring button flips the same setting the checkbox does
- **An applied setting says which one it was.** `applySettingSideEffects` fires `WOWEE_SETTING_CHANGED` with the key, so an addon can act on a client setting when it is clicked rather than at the next reload. Reading a setting was never enough on its own: an addon has no way to notice a value it is not told about
- **A search box on the trainer, and the twelve auction categories.** The trainer's list is a hundred rows deep at a tradeskill trainer and had the scroll bar and three type filters to get through it. The match is the client's rather than the panel's, because the panel identifies a service by its position and every binding that takes a service index has to agree about which service index 3 is

### Fixed
- **A coloured label drew to the left of its own rect.** `sizeFontStrings` measures a font string stripped of its markup, and the draw measured it raw - so the extent came back wider than the box by however long the escapes were, and centring divided that difference in half and moved the text by it. `"|cff20ff20Available|r"` is twelve characters of colour code around nine of word, and the trainer's filter menu is the one place whose dropdown entries carry them: its three rows drew a good way left of where they were placed, over the ticks sitting in the gutter at each row's left edge
- **No filter on the trainer had ever turned anything off.** The dropdown clears a category with `SetTrainerServiceTypeFilter(value, 0)`, and `lua_toboolean` answers true for 0 - only nil and false are false in Lua - so every attempt to hide one set it instead. Changing a filter also has to redraw the list and nothing was asking it to: the dropdown's OnClick resets the scroll bar, which reaches `ClassTrainerFrame_Update` only when the value moves, and a list already at the top moves nothing. The trainer now opens on what can be learned now rather than on everything
- **The "Have Materials" tick rebuilt the recipe list behind a window still drawing the old one.** Both trade skill filter dropdowns call `TradeSkillFrame_Update` themselves; the checkbox's OnClick is one line - the setter - and then nothing. It raises `TRADE_SKILL_FILTER_UPDATE`, which `TradeSkillFrame_OnEvent` answers by reselecting the first recipe rather than keeping an index that no longer names the row it did
- **A tailoring trainer had a warrior's sword for a portrait.** `getInteractNpcGuid` lists the trainer among the windows it answers for and never asked the trainer; `SMSG_TRAINER_LIST` closes the gossip that led there, so by the time the panel is up the gossip row returns 0 as well. With no unit to render the portrait kept the stand-in `SetPortraitTexture` stamps when it cannot get a face, which is a class circle
- **Sorting the bags shuffled them.** A sort computes the finished layout, writes it into the model in one go and then sends the moves that get the server there - and `swapContainerItems`, which dispatches that queue, had since gained a local move of its own for drag-and-drop. So every queued move permuted a layout that was already final, and a merge, which the server answers by combining two stacks, was applied here as a swap of two slots. Nothing told the interface either: bag frames redraw on `BAG_UPDATE` and the sort fired none, so a correct layout sat behind an unsorted picture
- **Hovering an item you already wear showed a blank panel.** The comparison refused when the worn item was the hovered one, on the grounds that comparing something against itself says nothing - but the comparison answers "here is what you have in that slot", and that does not stop being true because it is the same item. The blank came from the refusal path clearing the tooltip's lines without hiding it, so the panel shown for the previous hover stayed on screen empty. A ring shows why the refusal was wrong on its own terms: wearing one copy and hovering another, index 1 is the copy worn and index 2 the other ring, so refusing the first compared against one hand only
- **A name behind a building was drawn through it.** Nameplates were culled by distance and by the frustum and by nothing else. `WMORenderer::segmentBlocked` answers whether solid geometry stands between two points - a sight line rather than a step, so no player radius and no step height, and it walks the whole segment where `checkWallCollision`'s group pre-pass only keeps groups near its destination and would never look at the wall in the middle of a forty-unit ray. Cached per unit and refreshed when either end moves or every fifteen frames, since the geometry between them streams in and out
- **The minimap was painted over by water.** Water leaves the scene pass deliberately, so that the refraction copy is taken from a scene without water in it, and draws last in a continuation pass - so anything recorded before it ends up underneath. Swim spray had the same fault and was moved into that pass; the minimap is the more visible of the two, being a fixed disc in the corner that any water on screen painted over
- **Mail with gold attached could not be sent.** The SEND_MONEY dialog is `if ( SetSendMailMoney(...) ) then SendMailFrame_SendMail() end`, and the setter answered nothing - so the confirmation appeared, Accept closed it, and the letter with everything on it stayed put. Attaching gold is the only path through that dialog, which is why mail without it was fine
- **Chat text was drawn above its own window, through the tabs.** The draw loop checked where a message's *last* row would go, and a wrapped message is drawn from as many lines above that as it needs. `"Total time played: 1 day, 4 hours, 23 minutes"` is two rows and the first thing said on every login
- **Enter did not open the chat box.** Slash has always come from this client's own input layer and worked; Enter came only from the keybinding, which ends in `ImGui::IsKeyPressed` and never answered true in the world - so there was no key that opened the box and typing had to begin with a slash. Pressing slash then typed it twice: the box opens with a slash already in it and SDL sends the same press again as text, which lands or not depending on whether it arrives before or after the box takes focus
- **What you typed into the chat box was drawn at a third of its colour.** An edit box draws its own text and sorted at the frame's own level - below everything the box owns, and a chat input box owns `UI-ChatInputBorder-Mid2`, a dark strip across its full width in the BACKGROUND layer. The text was drawn white and then shaded by the box's own background art, while the "Say:" header beside it stayed bright because that one is a font string in ARTWORK. Measured at the pixel: (255,255,255) for the header, (81,82,81) for the text. It sorts among its own regions now, the way a status bar's fill already did
- **`GetFont` answered `Fonts\FRIZQT__.TTF` whatever the widget was set to.** FrameXML reads a font back in order to write it again - `FCF_SetChatWindowFontSize` is `local file, _, flags = frame:GetFont()` then `frame:SetFont(file, size, flags)` - and every chat window runs it when it applies its saved settings at VARIABLES_LOADED. So the round trip took ARIALN off the chat and its edit box and put FRIZQT back, every login
- **A UTF-8 BOM at the head of a Lua file failed the whole file on line 1.** Windows editors write one and a great many addons ship them; the real client takes those files. `LibStub` also carried no `minor`, and every published copy of LibStub opens with `if not LibStub or LibStub.minor < LIBSTUB_MINOR`, which compared nil with a number and raised on the first file of the first embedded library - so every Ace3 addon died before it began. `GetAuctionItemClasses` returned nine categories in its own order where the real client returns twelve, and addons index it positionally
- **Font strings had no wrap methods, and a file an addon names but does not ship was a failure.** `SetWordWrap`, `CanWordWrap` and `SetNonSpaceWrap` existed only on the frame metatable, so anything built by `CreateFontString` raised on the first call. Addons routinely list localisations they no longer carry; the real client loads what is there and says nothing
- **`GetItemFamily` was unbound and `BagFamily` was parsed and thrown away.** The mask says which specialised bag an item belongs in, and on a bag what that bag accepts. Callers hand the answer straight to `bit.band`, as they can against the real client where it is always a number
- **`GetInventoryItemLink` raised on a slot that is not a number.** The idiom for "this bag has an equipment slot only if it is not the backpack" is `local equipSlot = bag > 0 and ContainerIDToInventoryID(bag)`, which hands it `false` for the backpack; the real client answers nil. `GetInventoryItemTexture` and `GetInventoryItemCount` had it too
- **`UnitName("player")` answered "Unknown" before the player's entity resolved.** That is the right answer for a stranger whose name query has not come back and the wrong one for the player: the client knows who they are before anything else, and `world_loader` reads that same name from the character list to set up per-character SavedVariables two lines before it loads the addons. Addons ask at load and keep the answer
- **A questgiver's mark took the gossip icons over the status the server sent.** `SMSG_QUESTGIVER_STATUS` carries a value worked out for exactly that question; the icons in a gossip list cannot say as much, since a quest that is finished and one that is not both arrive as active. Overwriting with them turned a turn-in's gold ? grey, or replaced it with the ! of whatever else the NPC was offering - and only once the player had opened the window, which is why the mark looked right until it was looked at
- **Presenting a frame whose submission failed queued a wait nothing would satisfy, and the recovery it described did not happen.** `recreateSwapchain` only creates or destroys semaphores when the swapchain image count changes, so marking the swapchain dirty leaves the signalled `acquireSem` in place for the next `vkAcquireNextImageKHR` - which is undefined, and the driver answers by losing the device. `resetFrameSyncState()` is called before the return. Thanks to @fabge (#139)

### Removed
- **The bag-window controls on `InventoryScreen`.** `setSeparateBags`, `setShowKeyring`, `setBagScale` and the six accessors and six fields beside them were a write-only sink: set from two files and read by none, this class included, since the window they belonged to was handed to FrameXML. The settings themselves are live again, driving the combined bag window through `WoweeGetSetting`

## [v3.1.15] - 2026-08-30

### Fixed
- **Logging out and back in without quitting doubled the whole interface.** Character select cleared the flag saying addons were loaded and did nothing else, so the Lua state still held the whole of FrameXML while the client believed it held nothing - and the next world entry ran the load again. `WidgetTree::create` appends and never replaces, so every frame existed twice, one copy sitting exactly on the other. The interface now goes down with the character that leaves the world, before the disconnect so `PLAYER_LEAVING_WORLD` still has a world to report on, and the saved variables are written under the name of the character they belong to rather than whoever logs in next. `/reload` had the same fault from the other side: the widget tree is a member of the Lua engine rather than part of the state it closes, so it survived a reload and the second interface was appended to the first
- **A letter or a note opened to a blank page.** Three faults, each hiding the next. `SetText` on the frame metatable handles an edit box, a tooltip, and a font string made on demand for buttons alone - a `SimpleHTML` matched none of them, so the words went into a field `GetText` could read and nothing could draw. Text is only painted for a `FontString`, and a `SimpleHTML` is a frame, so even once the words reached the widget the draw order dropped it as a bare frame with nothing to paint. And `SetScrollChild` recorded the child without placing it: a scroll child carries no anchors of its own because the scroll frame positions it, so ours fell back to a default rect and the page inherited it - 270 units wide starting at x=173 inside a frame 384 wide, which is why every line was cut mid-word and the text began part way down. A `SimpleHTML` also defaults to left, as a page of prose does, where the tree's default suits a button's label
- **Shift-hovering an item showed no comparison unless the key was already down.** `GameTooltip`'s `OnTooltipSetItem` is the only place FrameXML asks `IsModifiedClick("COMPAREITEMS")`, and that script runs when a tooltip is built and never again. Nothing in the interface listens for `MODIFIER_STATE_CHANGED` on a tooltip - the state driver, the multicast bar and the paperdoll frame are the three that listen at all - because the real client re-fires the tooltip itself when a modifier changes. The event was fired here and nothing acted on it, so holding shift before hovering compared and pressing shift while hovering did nothing
- **A comparison described the worn item as a plain one.** The shopping tooltips are built from the worn item's id, and an id is a template: both the enchant and the random suffix live on the instance in the slot. A "Durable Belt of the Eagle" compared as a plain Durable Belt with neither its intellect nor its stamina, because the template has neither and the suffix is where they are. The same omission left the suffix off the name. A linked item read as unenchanted too - `SetHyperlink` took the id out of the link and stepped over the enchant in the very next field
- **A tooltip opened before its item data arrived kept the gaps.** `_GetItemTooltipData` answers nothing for an item that is not cached and asks the server for it, and nothing announced the reply, so the stats stayed missing until the item was hovered a second time. Worst on a comparison, where the item compared against is one the player has worn rather than hovered and so is usually the one not yet known
- **Every coin in the interface was drawn as a gap.** The per-frame upload pass collected the textures named in a widget's own fields; an inline one is named inside the text, so nothing ever asked for it to be uploaded. `|TInterface\MoneyFrame\UI-GoldIcon|t` was parsed, given its width and drawn as nothing - that is every sell price, and every other inline texture in the interface. Tooltip width was measured from the stripped text as well, which drops a picture entirely, so a sell price was sized to its digits alone
- **The money frames wrote "1g" beside a gold coin.** They had been writing the letter and clearing the coin, because the coins sliced out of `UI-MoneyIcons` read as marks over this client's own money bar art - two sets, so the interface's own came off. FrameXML owns the money frame now and draws one set, which renders, and the letters were what was left over. Only the colourblind branch writes a letter, and it is off
- **Money on a corpse was always a heap of gold.** The loot slot's texture was pinned to one icon whatever the amount, so eight copper looted from a pile of gold. It picks by amount now, on the thresholds the rest of the client already uses
- **The quest log showed `$N` where the player's name belongs.** `$n`, `$c`, `$r` and `$gmale:female;` arrive as literals and only the client can resolve them. The quest giver's own panels had done it since they were written; the log pushed its strings straight through, so the same quest greeted the player by name while it was being offered and by two characters once accepted, which is where it is read most
- **A finished quest kept the grey question mark over the giver's head.** `SMSG_QUESTUPDATE_COMPLETE` marked the quest complete, announced it and returned, where every other completion path re-asks the nearby givers what their mark should be. It looked intermittent because a giver is asked about as it spawns: an NPC walked up to fresh answered correctly, and one already loaded when the quest finished kept the stale mark until the area was left and re-entered
- **A monster chat line could be built out of nothing.** The receiver name's length was taken on trust, so a length past the end walked the read position off the buffer - and `readUInt32` answers zero there, which passes the message length's own bounds test and delivers an empty line no server sent. A length of 256 or more was skipped by nothing at all, so the message length read the name's own bytes. The length is asked for before it is read now. Thanks to @fabge (#137)
- **A building part-way onto the GPU survived a map change.** `clearAllQueues` listed twenty-one containers and not the pending WMO uploads, and the upload only gives up when the renderer pointer is null - so a transition left it finishing against a renderer that no longer knew the model, and a transport registered itself against the world it was not in. Thanks to @fabge (#138)

## [v3.1.14] - 2026-08-29

### Fixed
- **The account's session key was written to every log.** `GameHandler::connect` printed all forty bytes at INFO on each world login, and `computeAuthHash` printed them again at DEBUG along with the hash input, which ends with the same forty. That key is the shared secret the world handshake proves knowledge of and the header cipher is keyed from - anyone holding it can authenticate as the account and decrypt its traffic - and the log is the file players are routinely asked to attach to a bug report. The lengths are logged instead, which is all an AUTH_REJECT diagnosis ever needed. Thanks to @fabge (#134)
- **Nothing in the bank window could be dragged, and then it moved the wrong thing.** Two faults, one behind the other. `bankframe.lua` picks an item up with `PickupContainerItem(BANK_CONTAINER, id)` and `BANK_CONTAINER` is -1; both halves of that function read the container by hand and knew two of the six, so the pickup answered "nothing there" for every occupied square and the drop asked `wornBagContainer` for container 17. With those routed through the shared helpers the drag reached the *source* mapping, where -1 is two different places: the paperdoll records it for a worn item, and the bank's own slots are numbered with it. Every negative source read as equipment, so bank slot five went out as equipment slot four. The flag that tells the two apart was already beside the cursor and was not being read; the same hole made a worn helm dropped on bank slot one read as "back where it came from" and do nothing
- **The bank's bag row addressed the wrong slots, and the button that buys one did not exist.** A bag button's id is the container number of that bank bag - five through eleven, which `bankframe.lua` says itself by greying out an unbought slot with `(button:GetID() - 4) > GetNumBankSlots()` - and it was counted from one, so the row sat four slots along and a bag in the first slot had no button showing its icon. `PutItemInBag` took the four worn slots only, so a bag clicked onto a bank slot opened whatever was already there. And `BankFramePurchaseButton` was never created: Blizzard declares it `virtual="true"` while nesting it inside another frame's `<Frames>`, which the real client builds regardless - a template is declared at the top of a file, and a nested element has a parent, which is what an instance has. Six frames in the shipped interfaces are written that way and all six are real, `MovieProgressBar` among them, which `movierecordingprogress.lua` drives by name
- **The bank is not the same shape in every expansion.** Vanilla has 24 general slots and 6 bank bags where 2.0 onward have 28 and 7, and everything after the general slots moves with the count: turtle's `Player.h` puts `BANK_SLOT_BAG_START` at 63 and `KEYRING_SLOT_START` at 81 where 3.3.5 has 67 and 86. All of it was fixed at WotLK's figures, so on vanilla every bank bag operation named a slot four along and every keyring one five along. Only the sending side was affected - contents come off update fields, which are already per-expansion - and the 24 general slots were right by luck, both layouts starting at 39
- **Selling a stack at a vendor sold one of it.** All four sell sites asked for a count of one with the slot's own stack count in hand, and the auto-sell sweep added one unit's price to the total it reported. Thanks to @fabge (#136)
- **A chat message could be built out of nothing.** The declared length was checked against a ceiling and not against what the packet actually held, and `readUInt8` answers zero at the end of the buffer without advancing - so a length longer than the packet produced a NUL-padded line and reported success, and a length of 8192 or more skipped the message and read its first byte as the chat tag. Two `readSizedString` results were also discarded, where a false means the declared name length is a lie and reading on consumes the guid behind it. Thanks to @fabge (#135)
- **Rearranging bags on the bar with their windows open left them unusable.** `swapBagSlots` moved the bags and told the interface nothing, so an open `ContainerFrame` went on naming the container it was built for and a click in it acted on that one. The real client fires `BAG_CLOSED` and `ContainerFrame_OnEvent` hides that frame, which is the whole of what closing and reopening was doing by hand
- **The client's own addons have never been in a release.** The build copies `addons/` next to the binary and every staging step copied the binary, the extractor, the scripts, the assets and `Data` - so `WoweeAllBags`, which is the combined bag window and the Sort Bags button, existed in a local build and in no download. Both were drawn by this client until the bags were handed to FrameXML, which has neither
- **The login screen's buttons were drawn over the sheet's own edge.** 3.1.13 moved the rule under each heading down to clear the descenders and left the card's height computed off the em, so the sheet came out about a third of a title's height short of what was drawn into it and the footer, the settings gear and the close cross went over the bottom. Both halves read one measurement now
- **A stack could not be split by typing the number.** `StackSplitFrame`'s key handler passes digits straight through on purpose - they belong to OnChar, which builds the number up ten at a time - and OnChar was never dispatched: typed text went to the focused edit box and was dropped when there was none. It reaches the frame that asked for the keyboard now, one character at a time
- **Disenchanting asked whether to bind the item, and offered to destroy things it could not touch.** `completeItemUseOnItem` read the target and never the spell, so a bind-on-equip target raised "Enchanting this item will bind it to you" in front of a cast that turns it to dust. It asks the spell what it does now - disenchant, prospecting and milling take an item apart rather than change it - with the effect ids read off the client's own Spell.dbc rather than recalled. A disenchant asks its own question instead, and only about uncommon-or-better weapons and armour, which is the rule the server enforces
- **Shift-hovering compared nothing for an item whose info had not arrived.** The comparison reaches the worn item through `GameTooltip:GetItem()`, which answers from a field only one of the three tooltip-fill paths was setting - and that same path was the only one firing `OnTooltipSetItem`, which is where the comparison is asked for. So it was not comparing badly; it was never asked
- **A bag said "Container" and nothing else.** The slot count was not reachable from the tooltip builder, so `CONTAINER_SLOTS` - the client's own "%d Slot %s" - could not be written. The subclass names the kind, so a quiver and an ammo pouch read as themselves
- **A burst of warnings cost a write syscall per line.** Every warning flushed the stream by itself, and this client puts its diagnostics at warning on purpose: one session's log was 1,270 lines in 48 seconds and all but five of them warnings, including 112 while FrameXML loads and 200 for a single takeover check. Warnings take the same 250ms interval as everything else now, which turns a burst into one write while still writing a lone warning immediately; errors and worse still flush at once, because a crash runs no destructor
- **The server's time was thrown away before WotLK.** `SMSG_QUERY_TIME_RESPONSE` was refused unless it carried eight bytes and turtle's own server builds it four long, so the whole response was dropped and the client never learned the time from the one packet that carries it
- **A quest in progress had no marker on a 1.12 client.** `IncompleteQuestIcon.blp` is 2.x's art; a vanilla `GossipFrame` holds `ActiveQuestIcon` and `AvailableQuestIcon` and nothing else, so the load failed twice and the head stayed bare. It falls back to the active mark
- **An inspect on a 1.12 realm reported itself as a truncated packet.** The guid is the whole answer there, which is the shape rather than a short packet, and every inspect wrote a warning into a log that is read for faults
- **`SMSG_SPELL_GO`'s target lists are full guids.** Restoring the order after #135 turned it round: turtle's own `WriteSpellGoTargets` writes both lists with the operator that streams a `uint64`, and packed is written explicitly through `GetPackGUID` for exactly the two fields at the head - the two this parser already reads as packed
- **A sweep probe that could not see its subject failed instead of skipping.** Building the headless FrameXML runner on a checkout that has never extracted the game turned eleven probes on against an interface that had not loaded, and five failed on frames that do not exist. `Data/` is committed while the interface is not, so they ask for `Data/interface` now - what `missing_input` already requires of the sweeps beside them

## [v3.1.13] - 2026-08-28

### Fixed
- **The bank had no tooltips, its bag row addressed the wrong slots, and the button that buys a slot did not exist.** Three faults in one window. `GameTooltip:SetInventoryItem` refused a slot above nineteen and a bank slot's id lands at forty and up, so none of the twenty-eight general slots answered a hover - and the bag row along the bottom only looked like the exception, because a bag button falls back to `GameTooltip:SetText(self.tooltipText)` when this returns false, which is the "Bank Bag" line rather than the bag's own tooltip. `BankButtonIDToInvSlotID` counted a bag button from one, and a bag button's id is instead the container number of that bank bag - five through eleven, which `bankframe.lua` says itself by greying out an unbought slot with `(button:GetID() - 4) > GetNumBankSlots()` - so the row sat four slots along, and a bag in the first slot had no button showing its icon. And `PutItemInBag` took the four worn slots only, while `BankFrameItemButtonBag_OnClick` opens with it and falls through to `ToggleBag` on a false, so a bag on the cursor clicked onto a bank slot opened whatever was already there instead of going in
- **`virtual="true"` on a frame nested inside another frame is a mistake, and the real client builds the frame anyway.** A template is declared at the top of a file; a nested element has a parent, and a parent is what an instance has. Six frames in the shipped interfaces are written that way and every one of them is real - 3.3.5 has `BankFramePurchaseButton`, `GuildFrameLFGButton` and `MovieProgressBar`, which `movierecordingprogress.lua` drives by name, and 1.12 has `BankFramePurchaseButton` and both LFG buttons - and none is inherited by anything, anywhere. The bank's purchase button is the one that shows: it was registered as a template and never created, so the whole path behind it - `PurchaseSlot`, `GetBankSlotCost`, `GetNumBankSlots`, the confirmation dialog, `CMSG_BUY_BANK_SLOT` - was bound and working with nothing to start it. Emitting both full interfaces either way differs in three files and two
- **Rearranging bags on the bar with their windows open left the windows unusable until they were closed and reopened.** `swapBagSlots` moved the bags and told the interface nothing, so an open `ContainerFrame` went on naming the container it was built for and a click in it acted on that one. The real client fires `BAG_CLOSED` with the bag's number and `ContainerFrame_OnEvent` hides that frame, which is the whole of what closing and reopening was doing by hand
- **Disenchanting an item asked whether to bind it.** `completeItemUseOnItem` is the one path for every spell cast on an item and it read the target rather than the spell, so a bind-on-equip target raised "Enchanting this item will bind it to you" - the wrong question twice over, since nothing is being enchanted and the item is about to be dust. It asks the spell what it does now: disenchant, prospecting and milling take an item apart rather than change it, and neither enchant warning belongs in front of one. Effect ids read off the client's own Spell.dbc rather than recalled - 13262 is 99 in 1.12 and in 3.3.5, 31252 is 127, 51005 is 158. A disenchant asks its own question instead, which the real client does not ask at all: the item is gone and there is no undoing it. Prospecting and milling keep the silence, being spent five at a time from a stack
- **The red rule under every heading on the login screens sat inside the letters.** The four headings place it one `titleSize` below the top of the text, which was right while ImGui squeezed a face's whole ascender-to-descender span into the size it was given. 3.1.11 made a size mean an em, so the ink reaches further down than the number names: Morpheus spans 2937 units of a 2167-unit em, and the rule was landing a third of a title-height up among the descenders. `inkHeight` asks the baked face how far its ink reaches and the headings place the rule, and what follows it, off that
- **A guild vault opened for a player in no guild.** `GUILDBANKFRAME_OPENED` went out the moment the object was used, before anything had asked. The server answers `CMSG_GUILD_BANKER_ACTIVATE` from a guildless player with an error and sends no list, so the window had nothing behind it and never would - tabs to click, no contents, and nothing to tell it from a vault whose contents had not arrived
- **An addon timer ran its OnUpdate against state its OnShow had not set.** Turtle's transmog frame is `CreateFrame`, `Hide`, and only then `SetScript` for OnShow, OnHide and OnUpdate. Hide counted a toggle for a frame with no OnHide to run, so the Show that followed was the second toggle - and Show fires OnShow itself only on the first, leaving the second to the visibility pass, which answers a pair of toggles only for a frame that is `visible`. A driver frame is never that: no anchors, nothing drawn, an OnUpdate and a pair of handlers to arm it. The OnUpdate pump runs those off the chain, so the two passes disagreed about whether the same frame was running. Hide owes nothing where nothing is hooked to it, as the real client owes nothing there either, and the pair branch reads the chain. Reported in #132
- **An edit box could not say what its own limit was.** `SetMaxLetters` and `SetMaxBytes` have been bound since that widget was written and neither getter ever was, so a handler asking called a nil and lost the rest of itself - turtle's options search box does exactly that from OnTextChanged, which is the handler that would have run the search. Reported in #132
- **A `<Script>` or `<Include>` naming a file that is not there said "cannot open".** Which reads as a lock or a permission rather than as a file the install does not have. It names the places it looked now. What one missing file costs is not one file: `STATICPOPUP_NUMDIALOGS` is declared in `StaticPopup.lua`, so without it `WorldFrame_OnUpdate` raised on its first loop and was disabled after five, and every static popup in the game was dead. Reported in #132
- **`--dbc-csv` converted nothing at all.** It looked for the extracted DBCs in `<out>/db`, which is where it *writes* the CSVs, so every name reported "Missing extracted DBC". They come out in `dbfilesclient/`, lowercased like every other extracted path, which is what it reads now. Reported in #132
- **Asking a DBC layout whether it has a field was reported as the layout missing one.** Spell.dbc carries `SchoolMask` from 2.x and `SchoolEnum` before it, and the spell book asks for both and uses whichever answers - so a 1.12 layout printed "does not declare 'SchoolMask'", and that report tells the reader their `dbc_layouts.json` is stale and to re-extract, which for a column their client never had is wrong twice over. `tryField` answers without reporting; a caller with nothing to fall back on still reports. Raised as a bug against a fresh extraction in #132
- **A log line could stop grep reading the rest of the file.** `race=` and `sex=` are `uint8_t` and were written as characters, so race 9 printed as a tab and sex 0 as a NUL - and a NUL makes grep take the whole log for binary and print nothing for any pattern in it, which is most of what a log is for. Found in a log attached to #132

## [v3.1.12] - 2026-08-28

### Fixed
- **The loot window's rows were built, and were not buttons.** 3.1.11 read `<LootButton name="LootButton1"/>` as an element named after a virtual `<Button name="LootButton">`, which is not the shape the file has: 1.12's `LootFrame.xml` declares `<LootButton name="LootButtonTemplate" inherits="ItemButtonTemplate" virtual="true">` and then `<LootButton name="LootButton1" inherits="LootButtonTemplate">`. Nothing declares `LootButton` at all, and `UI.xsd` does not define it either - the real client reads the type off what the element inherits, and all three of these are Buttons because `ItemButtonTemplate` is one. Created as Frames, the template's own `RegisterForClicks` and `<OnClick>` had nothing to act on and a loot row did not answer a click. The chain is walked when the frame is created rather than when the template is declared, so a template in a file loaded later still answers. Emitting the whole 3.3.5 interface either way differs in one line, which resolves the same both ways. Reported in #132
- **The chat menu's channel list broke at the second channel.** `GetChannelList` answered an id, a name and a disabled flag per channel to every interface, and 1.12's `FCFDropDown_LoadChannels` reads two at a time - `for i=1, arg.n, 2`, then `info.value = "CHANNEL"..arg[i]` - as does 3.3.5's `CreateChatChannelList`, written with select. So the flag was taken for the next channel's id and concatenated: "attempt to concatenate field '?' (a boolean value)", and the rest of the handler was lost. The chat menu's list on turtle and the chat config panel's on wotlk, the same fault in both. The flag is 4.0's and 4.0 keeps it. Reported in #132
- **The language menu was empty on a 1.12 interface.** Stock `ChatFrame.lua` opens `LanguageMenu_LoadLanguages` with `GetNumLaguages()` - Blizzard's own misspelling, in the shipped files, so the client they were written against answers to that name. Bound here under the correct spelling only, the missing-API fallback answered an object and `for i = 1, numLanguages` raised. Reported in #132
- **Hovering the minimap's tracking button killed the handler, and the button showed a missing icon.** `GameTooltip:SetTrackingSpell` was in neither the method table nor the no-op allowlist, so the lookup answered nil and 1.12's OnEnter raised on its second line, with the tooltip already owned by a frame that then wrote nothing into it. It renders the spell's own tooltip now. And `GetTrackingTexture` answered `Interface\Minimap\Tracking\None` for nothing tracked, which is 3.x's art: a 1.12 client has no `Interface\Minimap\Tracking` folder at all, and its `Minimap.xml` hides the tracking frame outright when this answers nil. Only 1.12 changes - the tracking dropdown and its None entry are 2.x's. Reported in #132

## [v3.1.11] - 2026-08-27

### Added
- **Bit-level packet access, and an expansion id with no parsers behind it now says so.** 4.x marshals a packet as a bit stream interleaved with the byte stream in one buffer, and a GUID as a mask bit per byte followed by the non-zero bytes XOR'd with 1, each pass in an order belonging to the opcode. `Packet` had no bit accessors at all; it has `writeBit`/`readBit`, `writeBits`/`readBits` and the two GUID passes, which take the order as an argument because the per-opcode tables have to be read off a running core rather than recalled. A byte write flushes the open bit byte and a byte read closes it, so none of the 181 packed-guid call sites has to remember to. `createPacketParsers` used to hand an unrecognised expansion WotLK's parsers, which misparses rather than failing
- **The 109 Cataclysm movement layouts, derived from a 4.3.4 core rather than transcribed.** 4.3.4 chooses the order of the bit and byte streams per opcode with no pattern between them - `MSG_MOVE_START_FORWARD` writes position Y, Z, X then guid mask bits 5, 2, 0, while `MSG_MOVE_HEARTBEAT` writes Z, X, Y then pitch, timestamp and fall bits - and none of the 109 follows from another. `derive_cata_movement` parses the core's own `MovementStatusElements` arrays into `movement_sequences.json` and `cata_movement.cpp` executes it, because 109 hand-written readers would be 109 chances to transcribe one wrong

### Fixed
- **Every label in the interface was drawn and measured at 82% of its size.** ImGui asks stb_truetype to fit a face's whole ascender-to-descender span into the height it is given; `<FontHeight>` means the em square, which is what every traditional font API means by a size - stb's own header calls the em mapping "probably what traditional APIs compute". FRIZQT__ spans 1215 units of a 1000-unit em. The width is the half that moves things: anything anchored to a caption's right edge landed short by 18% of that caption's width, which is how the auction house's rarity dropdown came to sit on top of the item level boxes it hangs off. `ExtraSizeScale` carries the correction, read per face off its own `head` and `hhea`
- **The chat box drew what you typed in the wrong face, at the wrong size, with no shadow.** An EditBox, a message frame and a SimpleHTML draw text of their own, and the XML says how by putting a `<FontString>` straight in the frame rather than in a Layer. Thirty-nine do, `InputBoxTemplate` and the chat window among them, and the emitter only walked `<Layers>` - so all thirty-nine were dropped, where `ChatFontNormal` is ARIALN at fourteen with a black shadow. The setters it needs were no-ops on a frame - `SetFontObject`, `SetTextHeight`, `SetShadowOffset`, `SetShadowColor`, `SetJustifyH`, `SetJustifyV` - and the edit box and message paths drew no shadow at all
- **Nothing on the buff bar said what a buff does.** The aura tooltip gave a name, a stack count and a countdown and never the effect, so Power Word: Fortitude never mentioned the 165 Stamina. `SetUnitDebuff` had less still - no stacks, no time left - and is the same builder now with HARMFUL in its filter
- **A tooltip nothing had filled yet lost its title.** `SetText` was refused unless the flag only the fillers set was already on, and the first line of a tooltip is a `SetText`, so the frame metatable took the refusal as "this is not a tooltip" and stored the words where a button keeps its label. A GameTooltip is one before anything has been put in it
- **A mounted player looked to everyone else like one landing over and over.** Ground contact breaks for a frame at riding speed, and the frame after it read as a landing: `MSG_MOVE_FALL_LAND` went out, and every client in range plays that as a landing on the mount. Crossing open ground sent several a second. The airborne interval is counted now and a landing is reported only for one long enough to have been a fall
- **The guild vault opened on an empty panel.** `CMSG_GUILD_BANKER_ACTIVATE`'s `sendAllSlots` byte was zero and the tab query's full-update flag was false; both reach `Guild::SendBankList` as its "with content" argument, so the client asked the server for a bank and told it to leave out what was in it. The reader also gated the tab-name block on the update flag *and* on the list being tab zero, which is Cataclysm's rule - 3.3.5 and 2.4.3 write it under the flag alone, so a tab query answered with the names attached had the item count read out of the tab count and the items out of the names. `GUILDBANK_UPDATE_TABS`, `_MONEY` and `_WITHDRAWMONEY` are fired now; the first is what runs `GuildBankFrame_SelectAvailableTab`, which is what picks a tab the player may look in and draws it
- **A hunter with nothing selected shot himself until he died.** An empty `SpellCastTargets` is `TARGET_FLAG_SELF` on the wire, and the server reads that as "the caster is the target" - it fills the unit target in with the caster and casts the spell there. The cast builder wrote it for any absent target. A spell whose `EffectImplicitTargetA` names an enemy now raises "You have no target" and sends nothing, which is what the real client does; self-casts and fishing clear the target on purpose and are what that flag is for, and a friendly spell still falls back to the caster where auto self-cast asks for it
- **The cursor over a vendor was the plain hand.** Two faults, either of which was enough. `NPC_FLAG_VENDOR` was `0x04` - one of the two bits in the run that nothing sets - so no merchant in the game ever read as one; the rest of the run is written out beside it now, and the two spirit flags were the other way round, which no caller could see because both are only ever tested as a pair. And the cursor asked the picker for `closestGuid`, the nearest entry point of anything the ray touched: a game object's fallback sphere is 2.5 yards against a unit's 1.8, so the stall or forge a merchant stands at answered first. `resolve()` is what a click acts on and carries the unit-over-object bias
- **An achievement banner appeared and stayed for the rest of the session.** `AlertFrame_AnimateIn` shows it, plays three animation groups in a row, then plays the `waitAndAnimOut` whose `OnFinished` hides it - and the second call raised, so everything after it was lost. A `<Texture>` may carry `<Animations>` of its own and only a frame's were emitted, so the glow and the shine had no `animIn`; regions keep their methods on themselves rather than on a shared metatable, so `CreateAnimationGroup` is copied onto them too. And an animation's `parentKey` was written on the frame rather than on its group, so `frame.waitAndAnimOut.animOut` was nil - every one of the six sites that reads one in the interface reaches it through the group, as WoW does. The same template shape carries the dungeon-completion and BNet toasts
- **Turtle's whole options framework failed to compile, and took a run of names elsewhere with it.** `OptionsFrame.xml` pulls its two Lua files in with `<Include>`, and an include was handed to the XML parser whatever it was: "expected an element" on `Options\Options.lua` and `Options\Functions.lua`, and with them `OptionsFrame_AddCategory` and every panel that registers one. Which element named a file does not decide how to read it - the extension does, both ways round. Reported in #132
- **Turtle's loot window came up with no buttons in it.** `LootFrame.xml` declares `<Button name="LootButton" virtual="true">` and then writes `<LootButton name="LootButton1"/>`, which the real client accepts and this reported as an unknown type, building nothing inside it. A virtual frame records what kind of frame it makes now, and an element naming one is created as that kind and inherits it. Reported in #132
- **One client's asset tree answered for another's missing files.** The base fallback resolves per file with no check on where the file came from, and a thin expansion tree leans on it - the wotlk tree here holds 18,943 files against the base tree's 199,468, so nine lookups in ten are answered by the base. Cataclysm makes it visible rather than merely wrong: its Azeroth is the sundered one, so a tile a Cata tree does not cover was drawn as the old world with nothing said. `asset_extract` records the expansion in `manifest.json` and the client checks it
- **An area trigger that refused said nothing useful.** The near-miss report needed the player inside the trigger's own flat extent before it would say anything, and a portal box is three yards across - so "I walked into it and nothing happened" was never the case it covered. It reports a pass within a few yards now, and prints the three rotated axes the box test actually compared rather than only the height. The cooldown branch moves to warning level for the same reason: a suppressed portal and a broken one look identical from the chair, and the window is ten seconds after any arrival

## [v3.1.10] - 2026-08-27

### Fixed
- **3.1.9 crashed at login on every Apple Silicon Mac.** `pthread_jit_write_protect_np` answers a process without `com.apple.security.cs.allow-jit` by trapping rather than by failing, and the app is signed with the hardened runtime and no entitlements at all, so the first Warden module the realm sent took the client out in `JitWriteWindow`'s constructor. Two things were wrong at once. The window was gated on arm64 macOS while the mapping it guards is gated on macOS *and* no Unicorn, and release builds have Unicorn, so the image was never mapped `MAP_JIT` and the window was pure liability; both now read one `WOWEE_MAP_JIT`, so the guard cannot come apart from the thing it guards again. And the entitlement is granted, because a build without Unicorn does map `MAP_JIT` and cannot without it. `verify_signature.sh` fails the release if the entitlement is not on the signature, which nothing checked before: a missing entitlement is not a signing error, so every existing check passed on the build that crashed. Reported in #131
- **A random suffix named no stats.** The suffix tooltip read `itemStatName`, which answers nothing for Strength through Spirit because a query response prints those from fields of their own. A suffix has no such fields, so "of the Boar" and every other animal suffix listed a name and nothing under it. `itemModStatName` names them
- **An item dragged out of a bag onto the world came back on the next bag update.** The drag release cleared the cursor whenever it landed on nothing, which is right for an action taken off a bar and wrong for an item out of a bag. The delete confirmation reads the cursor after the dispatch returns, so it found nothing to ask about
- **The auction browse tab's column headers sorted nothing on a single page.** Clicking one re-queries with the ordering attached, which is that tab's design, but AzerothCore only sorts once the result runs past one page, so a search returning fifty rows or fewer came back in the realm's own order however the headers were clicked. The page is sorted before it is drawn with the keys the click already set, and a page the realm ordered is left alone
- **An action-bar slot naming a key never found it.** `useItemById` walked the backpack and the four bags only, and a key lives in neither. `/use` with an equipment slot number reads that slot's item id and passes it here too, so the one call site written for equipped items could not work either. Both are searched last, so nothing that already resolved moves
- **The objective tracker listed quests from every zone.** `trackerFilter` defaulted to 7, which ticks "quests in other zones"; three is the stock value. Clearing that bit filters on `CURRENT_MAP_QUESTS`, which `WatchFrame_GetCurrentMapQuests` built from the POIs the realm had sent rather than from the player's zone, so that is rebuilt from the quest log's zone headers
- **Scrolling up scrolled down.** `hybridscrollframe.lua` is `if delta == 1 then up else down`, so a wheel reporting 2 or 3 went the wrong way. Down was never affected: every negative delta fails that test into the branch it wanted. The camera keeps the magnitude
- **The helm and cloak switches came back on at every login.** `helmVisible_` was written by `toggleHelm` and nothing else, so it started true each session while the realm still had the flag set. It is read from `PLAYER_FLAGS` on create as well as on change, because login delivers the player as a CREATE block
- **Every interactable answered the same hand cursor.** A vendor shows `Buy.blp`, a hostile the attack cursor and a corpse the loot cursor
- **Every session began windowed with vsync at its default.** The window is built from a `WindowConfig` written by hand, so the saved fullscreen and vsync choices were never read. They are applied beside `applySavedAntiAliasing`, before the first frame
- **An item dropped into the auction sell slot had no icon, and Create Auction stayed disabled.** `AuctionSellItemButton_OnEvent` is the only thing that draws that slot, it runs on `NEW_AUCTION_UPDATE`, and nothing fired it. `ValidateAuction` reads the stack and total counts that handler sets
- **A quest item could not be used at all.** `UseContainerItem` chose equip on `inventoryType` alone; some quest items carry one, so the right-click sent `CMSG_AUTOEQUIP_ITEM` and the realm answered `ERR_NOT_EQUIPPABLE`. Class 12 is never equipment
- **One frame of whatever memory held when the world map was opened.** The composite image's contents are undefined until the first composite pass and `ImGui::Image` drew it unconditionally. A zone change is not this case: `invalidateComposite` only says the picture is stale
- **The world map dropdowns came up empty.** `SetMapToCurrentZone` raises a recenter flag and fires `WORLD_MAP_UPDATE` at once, but the move happens a frame later, so `GetCurrentMapContinent` answered 0 while the dropdowns were being built. Zero is the branch that runs `UIDropDownMenu_ClearAll` and asks `GetMapZones(0)`, and nothing asked again. The map now says when it has moved, and `setMapByIndex` returns whether the pair was taken
- **An off-hand weapon swung with the main hand's animation.** Both places that asked for a dual wield tested `ONE_HAND` alone, so an off-hand-only weapon (INVTYPE 22) set no `hasOffHand`: no off-hand animation and no unsheathe from that hand. The off-hand swing also chose its chain from the main hand's `isFist`/`isDagger`, so a sword and a dagger each swung with the other's

## [v3.1.8] - 2026-08-21

### Changed
- **The interface is FrameXML's now, and the client no longer draws one of its own.** The last twenty-odd elements changed hands this release: the bags, the character sheet, the spellbook, the quest log, the objective tracker, the party frames, the micro menu, the game menu, the friends list, the who list, the guild roster, the trade window, the ready check, the page text, the talents, the totem frame, the dungeon finder, the battleground scoreboard, the raid warning, the achievement badge, the inspect window, the loot roll and thirteen static popups. Each was a window this client drew beside FrameXML's own, so each was being asked twice or drawn twice; what is left on this side is five shared surfaces the client renders *into* a frame FrameXML owns - the minimap, the world map, the zone text, the taxi picker and the settings panel behind the game menu
- **`WOWEE_FRAMEXML_UI` is gone.** It named the elements FrameXML drew instead of this client, one at a time, so a replacement could be tried and backed out. That choice no longer exists: the client's own version of forty-seven of the fifty-two elements has been deleted, so `=none` had stopped meaning "use the client's interface" and started meaning "draw nothing at all". `frameXmlOwns` now answers on whether FrameXML loaded and whether an element was handed back unbuilt. `WOWEE_LOAD_FRAMEXML=0` still turns the whole interface off, and there is nothing behind it
- **Warden's module signing key comes from the expansion profile.** It was one hardcoded constant, Blizzard's, extracted from a retail client - so a realm that builds and signs its own module logged a decrypt failure on every login and carried on, the check having no answer to give but "these differ". `expansion.json` may name the realm's key as `wardenRsaModulus`; omitting it keeps Blizzard's, which is what a realm running a genuine module wants. A key that is not exactly 512 hex characters is refused rather than half-read

### Added
- **`this`, `event` and `arg1`..`argN` for interfaces written before 3.0.** A 1.12 or 2.4.3 handler takes no parameters at all - its body is `this:RegisterEvent("VARIABLES_LOADED")` and `if ( arg1 == "player" )` - and reads the frame, the event and the payload off globals the client published before making the call. The convention is chosen from FrameXML.toc's own `## Interface:` number before the first file is read, published around every script dispatch, and saved and restored so a handler running inside another does not take the outer one's arguments with it. `getglobal`, `setglobal` and `gfind` come with it
- **GPU timestamps per pass.** The CPU stage timings showed `beginFrame` and `endFrame` taking 45% of a 25ms frame, and both of those are the CPU blocking - so the client was GPU bound and nothing measured where the GPU time went. Marks are written at each pass boundary into a per-frame-slot query pool and read when that slot comes round again; terrain, grass, WMO, characters, M2, water and shadows each report their own. Support is checked on the timestamp period *and* the graphics queue's valid bits, because a queue can report zero on a device that otherwise timestamps
- **A sweep for bindings that refuse a player's action in silence.** Three of the four faults found by hand this week were the same shape: the action arrives as a Lua binding, the binding declines, and nothing is said - so a verb that refused and a verb that was never wired look identical from outside. `silent_refusal_check` reads the 134 bindings that call an action verb on the game handler and reports the guarded returns that sit before the first thing the binding does

### Fixed
- **Vanilla and TBC interfaces put every frame on the screen at once.** With `this` unset, the first line of nearly every OnLoad in a 1.12 file raised - so no frame registered for an event, positioned itself or hid itself, and the whole interface arrived unarranged and unclickable. It became visible at v3.1.7, which is the release that removed the client's own frames and made FrameXML the only interface there is
- **A lost GPU device a few seconds into the character preview.** `descriptorInfo()` returns a texture's handles exactly as they are and declares `SHADER_READ_ONLY_OPTIMAL` over them regardless, so a texture whose upload or view creation failed wrote `VK_NULL_HANDLE` into a live descriptor. Sampling that is undefined behaviour and reaches an NVIDIA driver as a graphics engine exception, not as anything this client can catch. `isValid()` did not cover it either - it checked the image and the sampler and not the view, and the view is the handle that goes missing on its own, because `createImage` logs its failure and returns the image anyway. Every descriptor write of that shape now substitutes the known-good fallback and drops the set rather than the device when even that is unsampleable. Reported in #123
- **Every whisper the player sent was addressed to the player.** `CHAT_WHISPER_INFORM_GET` is "To %s: " and takes the same argument `CHAT_WHISPER_GET` does - the other person, in both directions - and the sender's own name went there
- **A whisper arrived with no sender at all.** `SMSG_MESSAGECHAT` carries a guid and no name, and the name is looked up from the cache, a nearby entity, the party or the guild roster - a whisper is characteristically from none of those. A line whose sender is unresolved now waits for the name query rather than going out empty, released the moment the name lands or after a second if nothing answers
- **An account that had never filed a GM ticket was told at every login that it had been suspended.** Status `0x0A` is `GMTICKET_STATUS_DEFAULT`, the answer when there is no ticket, and it was read as "suspended"
- **Eleven zones played another zone's ambience.** The area-id table was checked against `AreaTable.dbc` rather than remembered. Area 4 is the Blasted Lands and was filed under beach as "Barrens coast", which is how a blighted red waste came to have seabirds and surf over it; Icecrown played jungle, Zul'Drak answered for the Storm Peaks, and both draenei isles were off by one
- **A random suffix survived nowhere.** Bracers of Arcane Protection sat in the bag as plain bracers with nothing on hover to say otherwise: the tooltip is built from the item *template*, which has no suffix and no roll, and both are per-instance. The suffix is on the title line now with what it rolled in green underneath, and `GetContainerItemLink` carries it - and the permanent enchant - so a shift-click into chat describes the item in the slot
- **The rested bar went purple with rested experience still to spend.** `GetRestState` answered from the rest-state byte, which is whether the player is standing in an inn; the server clears it on walking outside while the pool is spent over the next several levels. It answers from the pool. `IsResting` keeps the byte, which is what the "Resting" indicator means
- **Right-clicking a bag item at a vendor put it on the cursor instead of selling it.** That is how 3.3.5 sells: the item is picked up and `PickupMerchantItem()` is called with no argument, and index zero means "put what the cursor is holding into the sell slot". This returned early on it, so the item was lifted, the sale was asked for, nothing answered, and it stayed stuck to the pointer
- **Dragging a food off the action bar into a bag moved the player's equipped bracers.** The cursor recorded where its item came from as a container number and every negative value meant the paperdoll, so a food lifted off button nine read as worn equipment in slot eight and the drop sent a swap naming the bracers as its source. An action slot holds a reference to an item rather than the item, so there is no source slot at all
- **Profession windows would not open, and then Create did nothing.** Two faults stacked. `Spell.dbc`'s reagent and created-item columns are read by name from `dbc_layouts.json`, and the copy in the extracted data directory is written once at extraction and never refreshed - the installed one predated both columns, so no spell had a reagent or a created item, every recipe filtered out, and no window would open with nothing in it. A field the layout does not declare now says so once, naming the file. Under it, `tradeSkillRows` returned the cached list by value while every one of its nine call sites took a pointer into that temporary and read it on the next line, so the whole panel was reading freed memory - which is what sent row 4 with an empty name and a spell id of 2661056113 to the server. It returns a reference, and an rvalue overload makes the old shape a compile error
- **The pet menu never offered to rename a pet.** A dead code path cleared `PET_RENAMEABLE` every frame to set two members nobody read, and `PetCanBeRenamed` answers from that same flag - so the interface asked after it had been taken
- **The macOS asset extractor could not open Terminal, and there was nowhere to say yes.** Sending an Apple event needs the Automation permission, and an app whose `Info.plist` carries no `NSAppleEventsUsageDescription` is refused outright rather than prompting. It asks LaunchServices to open the script instead, which needs no permission. The launcher also looks in `~/Applications` now, and the readme says to copy both apps out of the disk image - a permission granted to something running from a mounted image does not stick. Reported in #117
- **Opening the graphics options moved a setting nobody touched.** The sheet drops a panel of controls under a pointer that is still holding the button down, and at 1280x760 the ground-clutter slider lands where the gear was. A control can now be told to ignore the rest of the press that put it there
- **Two faults in Warden's native relocation loop, both reachable from module bytes the server supplies.** The bounds check added four to a `uint32` target, so `FF FF FF FF` wrapped to 3 and let the write land at image + 0xFFFFFFFF; and the absolute form kept its form flag in the value, so every absolute entry came out past the end of any image the parser accepts and was rejected. From #122
- **A module that will not unpack says why.** "Could not parse copy/skip pairs (all known layouts failed)" was the whole account, and the module cannot be attached to a report - it arrives encrypted under a key that is not kept. The log now carries the decompressed size, the header's own figure, the leading bytes, and per layout how far it got and which way out it took. A fourth layout and a search for a longer header come with it, both accepted only on an exact fill
- **`framexml_run` could not be built on a Homebrew prefix.** It is built from wowee's own target properties, and three of the four were copied - libraries, includes, definitions - but not the link directories, which is where pkg-config puts the path for a bare library name
- **Eight of the FrameXML sweeps read an interface that was not there and reported a clean tree.** `ROOT` was one contributor's absolute home directory, so each of them ran on exactly one machine - and `loaded_files` on a directory that does not exist returns an empty set, which is indistinguishable from a sweep that looked and found nothing wrong. Root is derived from the file's own location now, the way every other tool here does it, and the interface directory can be named on the command line so a sweep can be pointed at a particular expansion's. `framexml_live_stubs` was reading the defaults list out of the takeover source as well, which went with `WOWEE_FRAMEXML_UI`
- **A macOS CI failure on Apple's developer agreement read as a broken build.** notarytool's output is captured and the 403 named, so an account problem is distinguishable from a build that does not compile. The policy is unchanged: a master build that cannot be notarized still fails

### Removed
- **The GM command window and the social panel.** The first had been unreachable since the micro menu changed hands - its only opener was a button on this client's own bar - and its command reference is `/gmhelp` already; Max Out Character had no counterpart and becomes `/maxout`. The second had owned the party frames, boss frames, guild roster, friends list, dungeon finder and who window, all of which are FrameXML's, leaving one line that asks the interface to inspect the target
- **Twenty-four members nothing ever read**, and with them `WardenModuleManager`, which was constructed once and never touched again - its constructor created a cache directory on every start for a cache with no writer. The stored-and-never-read ceiling is zero
- **`window_flag_check` and `window_route_check`.** Both watched for this client opening a window of its own without asking who owns it, and every verb they scanned for has been deleted along with the window it opened. Each was already refusing to report a clean tree on an empty population, which is the right answer for a matcher with nothing left to match

## [v3.1.7] - 2026-08-19

### Changed
- **The screens before the game are drawn rather than asked for.** The login, realm selection, character selection and character creation screens no longer use ImGui widgets. What reads as ImGui is the shape of the controls themselves - the flat rectangles, the label on the right, the uniform spacing - so restyling could not have fixed a grey title bar and a drag handle sitting on a crayon drawing of a tavern. `paper_ui.cpp` is the smallest set of controls those four screens need, drawn into an ImDrawList as ink on paper: sheets with a hand-drawn border and taped corners, fields ruled like a form, a crayon button, pills, dropdowns, lists and sliders. The waver in every line is hashed from where the line is, so a control is the same shape every frame rather than boiling. The login screen leads with the account and the password and puts the address, port, expansion and asset override behind a disclosure; character creation lays its preview, its identity and its appearance out in three columns so it fits without scrolling. The login art now carries through all four screens instead of giving way to a black window after login
- **The caret and the selection are this client's own.** `text_edit.cpp` is the half of a text field that has nothing to do with drawing - where the caret sits, what is selected, and what Ctrl+Left does when the caret is already at the start of a word. It needs no font, no device and no frame, so it is tested: word motion through a hostname, a paste that arrives with a newline on the end of it, and a byte cap that must not cut a character in half. Every motion lands on a codepoint boundary, because half of a multi-byte character is not a place a caret can be
- **Grass thins by octaves rather than by a dice re-rolled every rebuild.** The re-roll was the pop: a ride toward a stand had blades blinking in at the rebuild cadence. Each distance doubling past the 45-yard near field keeps one cell in four by nested descent, so the far blades are always an exact subset of the near ones, and each blade carries its own fade distance and sinks by live distance from the player. Build cost grows with the log of the window rather than its area, which pays for the rest: the default range rises to 150 yards and the slider reaches 2000
- **Defaults sized for the machine.** Shadows defaulted to 4096, which is 64 MB a map and two in flight - 128 MB of depth before anything is drawn, refilled every frame, and a good part of the reports of this client running badly is hardware that was never going to carry that. The default is 2048, and 1024 on Android where GPU memory is the system's memory. The asset file cache took half of available RAM, which is a desktop rule; Android kills a process that passes its per-app limit rather than swapping, so a phone with 8 GB was being handed 840 MB
- **macOS is built and published for x86-64 as well**, and the retired macos-13 runner is replaced by macos-15-intel

### Added
- **A frame budget that reports itself.** The per-stage timings only spoke above 50ms, which names the stage that stalled and says nothing about where a frame's time goes. On a phone the whole budget is 33ms, so every stage was silent and the client was slow for reasons nothing reported. Each stage keeps a running average and worst case, and the breakdown prints every ten seconds

### Fixed
- **The character fell through the world on every login on a phone.** Asking for a height answers nothing both for a hole, which the character should fall through, and for a tile that has not streamed in, which it should not. Gravity could not tell those apart, so a device slow enough to enter the world before the ground arrived fell from the spawn point until the server killed it. Not gated to Android: it is a race, and a slow disk can lose it anywhere
- **A stalled package mirror read as a broken Windows build.** The x86-64 job installed its dependencies through the setup action's list, which has no retry, so one mirror at "less than 1 bytes/sec" failed the whole transaction before a single file was compiled. It now uses the retried step the arm64 job and the release workflow already had
- **The login background leaked its decoded image on every run** - 2.4 MB of pixels that nothing freed after they were copied to the GPU
- **A disconnect window that could never appear.** `AppState::DISCONNECTED` is set by nothing; a dropped world connection returns to login and says why there. What stood on that state was an ImGui window whose Return to Login button had no implementation

### Removed
- **The player, target, pet and focus frames, the cast bar, the buff bar, the boss frames, the durability warning and the error text.** All nine are the interface's own by default and clean in the readiness report, so around 3,200 lines behind their gates were the version nobody saw. Suppression goes with each of them: it hides the interface's frames for elements this client still draws, so leaving those rows would have hidden the mirror timers, the combo points and the boss frames with nothing left to draw them. The error sound stays - the interface plays none for a refusal, so removing the callback with the overlay would have made every one of them silent

## [v3.1.6] - 2026-08-18

### Added
- **The client runs on Android.** One arm64 APK built from the same tree, and it reaches the login screen, character selection and the world on a Pixel 9a. The release workflow builds and publishes it alongside the desktop archives. Game data is still the player's own: `tools/android/make_minimal_data.py` cuts an 18 GB extraction down to a profile a phone will hold, from 787 MB for the login screen and character creation to 12 GB with every map
- **On-screen controls.** Left thumb moves, right thumb steers, two fingers zoom. The stick drives the movement keys through a virtual key layer, so the movement state machine, the animations and the packets that announce them run exactly as they do from a keyboard. It is sized in density independent pixels, asks for more deflection sideways than forward, and while a finger is steering the character faces where the camera does
- **The interface scales itself to the display.** Density decides how much bigger than a desktop layout the client's own panels are drawn, held back so the tallest dialog's buttons stay on screen. The window scale setting reaches 3x for the same reason, and its range now comes from the schema row rather than from copies of the numbers in the loader and the applier

### Fixed
- **A DXT texture was invisible on hardware that cannot sample it.** The blocks go to the GPU as BC1/BC2/BC3; mobile parts carry ASTC and ETC2 instead and sample a BC image as nothing rather than failing. Walls came up untextured and doodads solid black, while character and interface art was fine because the appearance composer builds those as RGBA. textureCompressionBC is probed with the other device features and the loader unpacks to RGBA8 without it
- **Device selection refused hardware the renderer already coped with.** samplerAnisotropy, fillModeNonSolid and the two FSR2 compute features were required of the device, and every one of them already had a fallback further in - the sampler clamps anisotropy off, the terrain wireframe is a debug view, FSR2 is a setting. Four soft degradations were being turned into one refusal to start. Selection now names every device it saw and what each one lacked when it fails
- **VMA was handed a Vulkan version newer than the headers it was built against**, which it asserts on. The two do not have to agree
- **The zone was named twice**, once above the minimap by the interface and once inside the circle by this client
- **asset_extract did not link outside Windows where StormLib is static.** StormLib compresses with bzip2 as well as zlib and leaves both to whoever links it, but only Windows was given bz2. Reported by JonasAlv against Arch in #118

## [v3.1.5] - 2026-08-17

### Added
- **Grass, drawn by the GPU.** Off by default and marked experimental where a player reads it, since it is new. What grows where is read out of the map itself: a chunk's layers are composited the way the terrain renderer paints them, the ground-effect id of whichever layer wins names the doodads that zone plants, and the blades take their shape and colour from those - so a field carries the foliage its terrain texture is painted with rather than one plant everywhere. The population is a world-anchored lattice, so a blade keeps its place while the camera moves instead of the field resetting under it, and the cull compacts survivors into a single indirect draw. Density, height and draw distance have their own page in the interface's options panel
- **Textures upload as compressed blocks.** Terrain, M2 and WMO all send DXT to the device as it comes, rather than decoding to RGBA8 and generating a mip chain on the way. Measured over a session rather than estimated from the files on disk: 2,328 textures, 72 MB uploaded against 495 MB decoded, 85% saved
- **A texture with one level skips the staging buffer** where VK_EXT_host_image_copy is present. The pixels go into the image and the layout moves on the host - no staging allocation, no memcpy into it, no queue submission and neither layout barrier. Mipped textures keep the old path, because their levels are built by a blit chain that needs the submission regardless
- **Barriers are recorded as synchronization2 dependencies** where the device has the extension, through a wrapper that lowers to the legacy call where it does not

### Fixed
- **Escape closed the game menu but could never open it.** Before asking the interface, this client closed menus, special windows and all windows itself and then skipped ToggleGameMenu whenever one of those answered - which is a fragment of the very cascade ToggleGameMenu runs, in the same order, ending differently. The press was consumed before it could reach the step that shows the menu. Where the interface owns the menu it is now asked and nothing else
- **The client listed the characters and died the instant the world was entered.** setupUICallbacks binds references by dereferencing seven owned pointers, four of which are only created if the asset manager initialises; when it does not they stay null and the first callback to touch one writes through address zero. The wiring is checked before any of it happens and names which piece is missing, the game data path being the usual reason
- **The chat opened behind an opaque white panel with the text lost in it.** The panel is a white image the interface tints, so the colour this client stores is the whole of what it looks like - and it stored white at full alpha until v3.1.4. Fixing that default left every install that had already written the white to disk unfixed, so the fault outlived its fix. A saved pure white is now read as unset rather than as a preference
- **The music kept playing with the soundtrack turned off.** The track picker filters this client's own files out of the pool when the setting is off and then falls back to the unfiltered list if that left nothing - which in a zone whose tracks are all ours is every time, so the fallback could only ever be reached when the setting was off and defeating it was its entire effect
- **A grass or minimap setting changed nothing, and changing the soundtrack applied them.** Every subsystem's apply hung off the branch of whichever setting had been touched last. Each latches its own now, and the file is read once per change rather than once per frame
- **A bag could not be dragged out of its slot.** Picking one up set this file's own cursor and not the one every drop target reads, so the drop saw nothing held and the click fell through to opening the bag instead of moving it. A bag dropped onto an occupied bag slot now changes places with what is worn there
- **The number keys cast page one's actions for the whole session.** The page they read was moved only by the pager buttons on this client's own action bar, which the interface replaced - so the bar on screen paged normally and the keys did not follow
- **Player mail showed an empty sender.** Mail from a player carries a guid rather than a name, and the resolver that turns one into the other had been reachable only from this client's own inbox
- **Any .blp on disk could read two megabytes out of an eight-byte buffer.** A BLP header states its dimensions and its mip sizes separately and nothing makes them agree, but the decompressors sized their reads from the dimensions; the bounds check meant to catch it added two uint32s from the file and wrapped. Game data is untrusted input. The decompressors take spans and skip a block that would run past the end, and the comparison is done in 64 bits
- **Two WMO chunk loops added file-supplied sizes in 32 bits**, so a large one wrapped past its own bounds check and the parse walked on. Mis-parsing rather than an overrun, since the readers below cap themselves, but widened to match what the array reader eight lines up already did
- **Textures, shader modules, descriptor sets and audio allocations outlived the device they came from.** Shutdown now releases them in an order that holds, and reports what is still allocated when it is done

### Changed
- **The frame fence is a timeline semaphore**
- **The Warden emulator's two builds agreed on nothing.** Five constants sat inside the `#ifdef`, so the stub branch could not name them and zeroed its stack base, heap base and both API stub addresses instead. Never observable, since the stub reads none of them, but a field added to one branch alone would have made it a real one
- **This client's own tooltip and item-icon cache are their own units**, rather than parts of a bag window that no longer exists
- **A large sweep for clang-tidy's findings**: designated initialisers, range-based `for` over index loops, `emplace_back`, default member initialisers, `bit_cast`, and `std::function` parameters no longer copied. Precompiled headers for the headers measured to cost, and every one of the 166 tests is sanitized rather than the first two thirds

### Removed
- **This client's own trainer, auction house, vendor, loot, mail, guild bank, bank and barber windows, and its action, stance, bag, experience and reputation bars.** All of them are the interface's by default, so around 4,700 lines behind their gates had not drawn in a long time. What those windows were carrying for the rest of the client stays: the barber's style lists, costs and apply are exposed as Lua services the interface's own panel is built on, an action slot holding an item's spell still goes out as a use rather than a cast, and the bags still open when a vendor does

## [v3.1.4] - 2026-08-15

### Fixed
- **The flight map stayed open for the whole flight.** The taxi window's flag is cleared the moment the activation is sent, so the TAXIMAP_CLOSED fired on the server's reply saw an already-closed window and never went out. This client's own map and node list poll the flag and closed; the interface's own flight map only hides on the event
- **The flight master had no portrait, and his window did not close when you walked away.** Two members left on GameHandler by the handler split were never assigned after it, and the guid the interact-NPC and walk-too-far checks read came from those. Of the four windows that close when the player leaves the NPC, the taxi one alone did not
- **The quest dialog stayed on screen after the reward was taken.** Taking it put the fields back and announced nothing, and the interface's quest frame hides on QUEST_FINISHED and nothing else
- **Bank slots kept showing an item after it was moved to the bags.** The slot was announced from the field parse, but what a slot holds is written by the inventory rebuild that runs after it, so the frame redrew from what the slot had held a moment earlier and was never told again. It took closing and reopening the bank
- **Half the heals in the game refused instead of casting on you.** The self-cast fallback asked whether a spell's aim was 21, and measured over the shipped Spell.dbc, Holy Light and Healing Wave are 45 while Hand of Protection, Beacon of Light, Levitate and Intervene are 57. Those went out at whatever was selected and came back refused
- **Scrolls and bandages were sent at the selected enemy.** The item path asked the same narrow question. A scroll now buffs whoever read it rather than raising a targeting cursor
- **The character was re-aimed at its target five times a second.** Auto-attack pushed a facing update for as long as the attack lasted, so turning away with the mouse snapped straight back and backing away from something while fighting it was impossible. The turn happens once, where the attack is commanded
- **The tailoring window was titled "Two-Handed Axes".** The skill name lookup read its argument as a spell id and followed SkillLineAbility, while every caller holds a skill line id: Tailoring is line 197, and spell 197 is a Two-Handed Axes rank. The trainer's required-skill text had the same fault
- **Every recipe showed the same icon.** The trade skill pane drew the recipe spell's own icon, and a crafting spell carries its profession's picture rather than its product's - every tailoring spell in the shipped file is the same one. It now shows what the recipe makes
- **A gap between the torso and the legs where a belt would be.** Geoset group 18 is erased and rebuilt on every equipment change, and the belt was the one group with no base variant to fall back to. The older human male carries nothing there to lose; the Legion model carries the waist itself
- **Training costs read as three numbers in a row.** The coin pictures are taken off every money frame, the backpack's own art already drawing them, which left nothing to tell gold from silver. Each amount ends in the interface's own letter again
- **Chat emptied itself while it was being read.** The chat frame template asks for lines to fade two minutes after they arrive
- **The interface's fourth action bar checkbox did nothing.** It is labelled "Right Bar 2" and drives the left bar - action page 4 - so it was never matched to the setting behind it, and turning that bar on from this client's own panel left the checkbox unticked
- **An action dragged off a bar went back to where it came from.** Dropping it away from the bar removes it now, as the real client does; a right-release puts it back

### Changed
- **A wand is not a gun.** One inventory type carries guns, crossbows and wands, and only the first two were told apart, so a wand was shouldered and fired like a rifle. WOWEE_WAND_ANIM overrides the shot animation while the right one is chosen on screen
- **The mature language filter is gone**, list and control alike. It took its words from eleven English ones written into this client, so it filtered unevenly and filtered for players who had not asked. The spam filter beside it stays

### Removed
- **This client's own crafting, taxi, stable, book, achievement, GM ticket, gossip and quest giver windows.** All eight are drawn by the interface now, so none of them had appeared in a long time. Around 1,600 lines, with their state, and the openers that reached them route to the interface's own panels

## [v3.1.3] - 2026-08-15

### Fixed
- **`.tele` arrived in the wrong place on Vanilla.** MovementInfo has three layouts, not two: WotLK writes moveFlags2 as a uint16, TBC writes it as a single byte, and Vanilla has no such field at all. The teleport acknowledgement read that byte for anything pre-WotLK, which is Vanilla and TBC alike, so on Vanilla it took one byte too many and shifted x, y, z and orientation by a byte each. The coordinates that came out were garbage from the same misalignment every time, which is why three different destinations all arrived in the same wrong region. Reported as issue 113
- **The world was frozen at midnight - stars out, no sun, all session.** Server game time defaults to 0 until the server says otherwise, and zero is a perfectly good time of day, so "never received" and "midnight" were the same number. Every reader tests it for being non-negative before trusting it, so they all trusted it, the fallback to the local clock became unreachable, and the sky never moved. The sentinel is negative now, which is what every call site already passes when there is no game handler at all
- **The character fell through steep hillsides.** The slope limit cleared the terrain floor when the ground was too steep to walk, and a floor that is not there is not a wall: the player did not fail to climb, they dropped through the hill and kept going. The limit no longer removes the ground. A slope limit belongs on the movement rather than on whether there is a floor, and that is still to be written
- **The screen could flash green or red.** The brightness overlay pushed sixteen bytes into a shader push block that had since grown a matrix at its front, so the colour landed in the matrix's first row and everything the shader read was whatever the previous draw had left there. It runs on every frame with brightness above neutral
- **Gamma applied but never persisted between runs.** Settings load before the renderer is injected, so one later block is the only place brightness ever reaches the pipeline - and it marked itself done as soon as the renderer existed, whether or not the pipeline did
- **Street lamps swayed like saplings.** "street" contains "tree", a trap this list already caught for StreetSign and not for StreetLamp

### Changed
- **The shadows toggle is off the settings panel and shadows are held on.** Turning them off loses the device within a second; GPU-assisted validation reports nothing before it goes, so the fault is inside a shader and is not found yet. A setting whose only effect is to end the session is worse than a setting that is missing
- **Fullscreen keeps the desktop's shape** when the chosen resolution is a different aspect, rather than stretching an ultrawide display to fit a 16:9 selection. Issue 112
- **The minimap's north markers are off the zone name** - both of them, since which one shows depends on the rotation CVar

## [v3.1.2] - 2026-08-14

### Fixed
- **The player trod water almost on top of it.** The feet floated 0.9 below the surface, which against a neck 1.6 above them put the waterline around the knee. It is 1.45 now, so the character treads with the shoulders out and the water at the chest, the way retail does
- **Swimming went one way, strafed another and faced a third.** Forward came from the camera's 3D direction while strafe and facing came from the character's own, so panning the camera pulled the three apart and left the stroke animation pointing wherever the body had been left. The camera steers in water now, the way holding the right button steers on land - but only while there is movement input, so treading on the spot and looking around does not spin the character
- **Foam opacity comes down by about a third**, colour and alpha together, since lowering either alone leaves it as opaque as it was and merely paler

## [v3.1.1] - 2026-08-14

### Fixed
- **The foam band was twice the width it should be.** It reached 1.8 yards of depth out from the waterline, a figure that had been tuned by eye against a depth measurement ten times too shallow. With the scale corrected the same number drew twice the band, so it is halved
- **The camera juddered and shoved along slopes.** Built geometry and the ground are handled apart now: a wall or a pillar has a side to step around and is worth reacting to sharply, while a hillside has neither an edge to clear nor a steady height - the marched ground moves a little with every step the player takes. The ground no longer makes the camera try to yaw around it, its own limit is smoothed before it is combined with anything else, and it keeps a smaller clearance, the quarter yard on top of that having been felt as a push on every rise

## [v3.1.0] - 2026-08-14

### Fixed
- **Water foam covered whole lakes in hard-edged sheets.** The water shader linearised the depth buffer against a near plane of 0.05 while the camera's is 0.5, so every depth it read came out about a tenth of its real distance. The shoreline masks are thresholds in yards - foam out to 1.8, the wet band to 0.7 - and against a depth ten times too shallow they matched water far out into the lake rather than a strip along its edge. What was left of a boundary followed whatever the depth texture did at the lake bed's own triangle edges, which is where the straight lines came from. The camera's planes are handed to the shader now instead of written out a second time
- **The water vertex and fragment stages described one push constant range two different ways**, the vertex stage naming a float where the fragment stage has a vec2. Nothing read it, so nothing was wrong yet

## [v3.0.9] - 2026-08-14

### Fixed
- **The player sank into gentle hillsides.** The floor query interpolated the four corners of a terrain cell, but the ground that gets drawn is four triangles fanned from that cell's centre vertex, and the height format puts that vertex wherever the terrain artist needed it - commonly a yard or two off the plane of its corners on a slope. The two answers disagreed by exactly that offset, so the floor came out below the visible ground. There is one sampler now, shared by the mesh builder, the floor query and the clutter scatterer, and it reads the same surface all three draw
- **The minimap's compass "N" sat on top of the zone name.** It is anchored to the middle of the minimap and lifted onto the rim, which is where this client writes the zone. Taken off: the minimap here does not rotate, so north is always up and the marker was repeating what the dial already said

## [v3.0.8] - 2026-08-14

### Fixed
- **Tall narrow trees could be walked straight through.** A trunk was only given collision when the tree was over six yards across as well as four tall, so a conifer - twenty yards tall and four across - failed the width half, was classed as soft foliage and had its collision turned off outright. Height decides it now, with the width rule kept for the shorter, broader trees it was written for. A standing trunk on its own is solid too; stumps and fallen logs keep their exemption, being things you step over rather than around

## [v3.0.7] - 2026-08-14

### Fixed
- **Characters cast the shape of their bounding box rather than their own outline.** The shadow pass bound one white fallback texture for every caster and left its alpha-test flag at zero - the flag was never written after the buffer was created - so hair, capes and cloaks stamped solid slabs into the shadow map. Alpha-keyed batches now bind their own texture and cut a proper silhouette, while opaque ones keep the white fallback and cast solid as before. The texture a batch draws with is worked out by the same code the main pass uses rather than a second copy of it

### Changed
- **F1 and F4 are development keys and are no longer built into a release.** Neither is a binding the player chose or one the interface knows about, so a stray F-key quietly turning off shadows or opening the performance overlay arrives as a bug report about rendering rather than about a keystroke. Both still work in a debug build

## [v3.0.6] - 2026-08-14

### Fixed
- **The character shadow pass declared a descriptor set nothing ever bound.** Its pipeline layout carried a dummy at set 0, which pushed its parameters to set 1 and its bones to set 2 - making it the odd one out of the four passes sharing the shadow render pass, the other three of which bind their parameters at set 0. Binding set 1 while set 0 still carried another pass's incompatible layout left the parameters disturbed rather than bound, so the fragment shader read its alpha-test flags from nothing, thousands of times a session. The dummy is gone and the sets have moved down to 0 and 1

## [v3.0.5] - 2026-08-14

### Changed
- **The camera steps around what it hits instead of only backing away from it.** Pulling straight in is what put the camera on the player's neck the moment they set their back to a wall, and from inside their own head there is nothing to steer by. A few degrees of yaw usually clears a pillar, a doorframe or the corner of a building outright; when it does not, the camera still pulls in, but only as far as the remaining clearance needs. The turn eases in and out rather than snapping. Two extra rays at most, only on a frame that is actually blocked, and only when the alternative buys a real yard of clearance

## [v3.0.4] - 2026-08-14

### Fixed
- **The camera went through WMO walls, floors and ceilings.** Its raycast dropped every hit more than 0.90 below or 0.80 above the pivot, and the camera orbits and pitches - so at any real pitch the far end of the ray sits metres outside that slice and the wall simply was not there. The band was aimed at floor geometry underfoot, which the surface test already excluded, so it was rejecting only the walls it was meant to be finding. The pass also considered the wall list alone, and then narrowed it again to near-vertical, which is why a storey's floor, a vaulted ceiling and anything leaning met nothing at all. All solid surfaces stop the camera now, and surfaces it is nearly parallel to are the only ones dropped
- **A character's shadow read a descriptor that was not bound.** The character shadow pass binds its parameters once before its loop, and runs after the M2 shadow pass, which binds a set at a lower index under a different pipeline layout - which disturbs the binding rather than keeping it. The fragment shader's alpha-test flags were being read from a set the GPU no longer considered bound, thousands of times a session. Found with the new `WOWEE_VULKAN_GPU_VALIDATION=1`

## [v3.0.3] - 2026-08-14

### Added
- **`WOWEE_VULKAN_GPU_VALIDATION=1` instruments the shaders themselves.** The plain validation layer only checks API calls, so a fault that lives inside a shader - an index past the end of a storage buffer, a descriptor read that was never written - leaves the log clean right up to the device being lost, which says nothing about where. Set alongside `WOWEE_VULKAN_VALIDATION=1`; expect a large slowdown

## [v3.0.2] - 2026-08-14

### Fixed
- **Bushes did not give way when walked past.** The player brush was gated on the sway mode a plant happened to use rather than on its size, so it reached grass and the smallest plants and nothing else. Every plant up to about head height parts now, tapering off from there so a tree still stands where it is
- **Small foliage had stopped moving at all.** Plants small enough to be sorted with ground clutter had their own animation disabled by the classifier *and* the shader wind withheld as clutter, which between them left them frozen. The two are told apart properly now: only detail doodads, which play a sequence of their own, go without the wind
- **The wind stepped between two sizes.** A plant either normalised its sway against its own height or against a flat twenty yards, so a bush an inch over the line swayed roughly ten times less than its neighbour. It is interpolated across the range now; grass and full-sized trees both keep the amount they had
- **F4 toggled shadows on the key repeat.** Held down it flipped some thirty times a second rather than once, which F8 already guarded against and F4 did not

## [v3.0.1] - 2026-08-14

Ground cover, and four things found while making it move.

### Added
- **Ground clutter parts around the player and springs back.** Grass and weeds within reach lean away from whoever walks through them, quiver while that person is moving, and recover over the following third of a second. The bend reads from the player's position and from a trailing wake position, taking the stronger of the two, so standing still does not bend the cover twice as far as walking does. Clutter at a different height is left alone, so flying over a field does not flatten it

### Fixed - ground cover that was there and could not be seen
- **Most of every tile had no ground cover at all.** The per-tile ceiling was a running total spent in chunk scan order, so a tile's whole allowance went to its first few rows of chunks and the rest got nothing. Measured against Mulgore's own layers that filled about six of sixteen rows and left ten empty, which is why standing in the wrong part of a tile showed bare ground. The ceiling is shared out per chunk now: it bounds the tile as it did while covering all of it
- **There is four times as much of it.** Clutter keeps playing its own sequences: every detail doodad ships one bone and one sequence, and that sequence is not always a sway - a number of them carry a small insect or butterfly that flits around the plant, and the ambient life of a field is made of them. The shader wind stands down for clutter rather than swinging the same plant a second time at its own rate; only the player's passage is added on top. Clutter that is further away than it draws stops being stepped at all, which is what pays for the extra tufts
- **Foliage smaller than a tree barely moved.** The wind normalised height against twenty yards and displaced by an absolute number of model units, so a one-yard tuft travelled a fraction of a millimetre. Short foliage normalises against its own height and takes a proportional amount; anything tree-sized keeps the numbers it had
- **A frame could run out of room for instances.** 16384 was enough before there was this much ground cover; past it whole models were dropped for a frame, which reads as clutter blinking rather than as anything being over budget

### Fixed - the character select screen
- **A rectangle of the character was missing, with the scene behind showing through it.** A fading instance sends every one of its batches through the pipeline that writes depth, so a fading character's own solid parts keep sorting against each other. The glue screens' backdrops are scene models, and their cloud and haze cards ask for no depth write and animate their alpha - so almost every frame those cards went down the writing pipeline and stood in front of the character as invisible occluders. The Forsaken scene alone has eight such materials

### Fixed - the video options
- **Anti-aliasing was listed twice, once without a dropdown.** The row carried the same name as the section heading above it. It is called Multisampling now, which is what the game's own video options call it
- **Windowed mode sat on top of the UI scale slider.** It is anchored to the right of vertical sync, which hung off the refresh-rate dropdown this client removes; closing that gap pulled both up a row. Closing a gap is right down a column and wrong across one, so windowed mode moves into the left column, into the space three removed checkboxes left

## [v3.0.0] - 2026-08-14

The original interface. This client now draws World of Warcraft's own FrameXML
rather than an interface of its own, and most of what follows is the work of
making that true: the windows the game ships, fed by a client that had to learn
to answer them.

Two thousand commits, so this is grouped by what changed rather than by when.
The interface sections come first, then the settings screen behind it, then the
world, the picture, the sound, and the checks that hold all of it in place.

### Corrected - work here that was built against the wrong model
Four things were written down here that the client already owned. A copy does not fail; it answers plausibly and slightly wrong, which is why none of the checks on this work caught any of them.
- **Equipment sets are the server's.** They were kept in a file beside this client, so the character's real sets were invisible and anything saved through the manager would not have existed for anyone else - this client's own paperdoll included
- **A key the client acts on is read from the client**, every time it is asked. It was copied once at startup, and the settings panel can rebind it
- **The reputation thresholds have one home**, shared by both interfaces. They agreed except at the top of the last band, which nothing else constrained: a faction at exalted drew an almost empty bar
- **The reputation list reuses the faction mapping that already existed** rather than reading the same file again to rediscover it

### Added - things that could be seen but not done
- **A party invitation could not be accepted.** Nor a guild invitation, a resurrect, or a duel: all four popups already appeared, and none of their eight buttons was connected to anything
- **The death popup announced the death and offered no way out of it** - releasing the spirit and resurrecting at the corpse both do something now
- **The mailbox** reads letters, takes coin and attachments, deletes, returns and sends. An attachment is asked for by its own id rather than by where it sits in the letter, which is what the request carries
- **The trade window** shows what each side has offered and lets items be placed and taken back. The other side's slots stay read-only
- **Equipment sets** - saved, used, deleted and shown, reading the list the server already sends and asking it to make the changes
- **The character sheet offers what fits a slot** when one is clicked, and **shows what a quest pays** in the quest log
- `/friend`, `/ignore`, `/use`, `/equip`, `/readycheck`, `/dismount` and `/script` all reach something now. Both list commands toggle, so naming someone already on the list takes them off it
- **Names complete themselves** as a whisper or mail address is typed, from the group, the guild and the friends list

### Fixed - errors the interface raised on its own
These are the ones that stopped something working rather than leaving it empty. A missing function is mostly harmless, because an undefined global answers nil and nil reads as false in a condition; what breaks the interface is a function that exists and is the wrong shape, because Lua raises rather than shrugging.
- **Abandoning a quest from the quest log.** `AbandonQuest()` is called with no arguments and the binding demanded one, which raises rather than returning nothing, so it had never once worked. Abandoning is also two steps - the log marks the quest, a confirmation shows its name - and only the second existed
- **The talent frame, the moment a point was staged.** `GetTalentInfo` returned eight values where ten are read; the frame puts the ninth into the rank it displays and compares that against the maximum. The same call also handed back no icon, which the interface reads as an empty slot, so every talent button drew blank - and reported every talent as learnable however deep in a chain it sat
- **Levelling up.** `PLAYER_LEVEL_UP` carried the level alone, of nine values the chat frame reads, and it tests the third to decide whether to mention mana. Every one of them was already parsed and simply not passed
- **Gaining talent points**, for the same reason: `CHARACTER_POINTS_CHANGED` is read as a count and was fired with nothing
- **Dying.** `GetReleaseTimeRemaining` is asked for the moment the player dies and compared against zero
- **Hovering the performance bar**, which adds up what every loaded addon uses
- **Following a player**, whose name was in scope at the call and not passed
- **Selecting anything a trainer offers**, which read a third cost the binding never returned
- **Opening the mail**, every time a letter arrived
- **Confirming a profession** at a trainer
- **The talent frame the moment a point was staged**, which is how talents are spent at all
- **Hovering the performance bar**, which adds up what every loaded addon uses

### Fixed - a window that worked but was never told anything
A panel needs three things: functions that answer, an event that opens it, and an event that says it is done. Only the first was being checked.
- **The quest frame opened on three of its four steps and closed on none.** The panel shown when a quest is handed back unfinished had its text ready and no event to draw it on, and nothing hid the frame afterwards, so it stayed open over whatever came next
- **A deleted letter stayed open showing nothing**, and applying an equipment set never told the manager it had finished, so the manager did not refresh or release the slots it was told to ignore

### Fixed - drawn wrongly rather than not at all
- **Every pet ability was greyed out**, because the frame asks whether a slot is usable and nothing answered
- **The right-click menu disabled duelling, trading and inviting**, because it asks whether the player is in control of their own character
- **A message frame kept a hundred and twenty-eight lines** whatever it asked for; twenty-two of them ask for three, and drew far past their own box

### Fixed - drawn twice
A window whose functions all return nil stays empty and unnoticed, and appears the moment they start answering. Finishing three APIs opened three windows that had been quietly present.
- **Every server refusal was shown twice** - "out of range", "not enough mana" - once by each interface, because this client fires the event the original's error frame listens for
- The extra action bars, the combo points, the pet's cast bar, the totem bar and the talent screen were each drawn by both
- **The quest log's list of quests was never suppressed at all**: the name listed for it belongs to no frame, which looks exactly like a frame that never opens

### Added
- **A reputation panel.** Standings arrive by an index that is not the faction id, and only Faction.dbc knows which is which; nothing had ever resolved it
- **Key bindings**, read from the file that declares all 275 of them, which was never loaded - the list had nothing to list
- The quest giver's dialog, its greeting, and the gossip window's list of an NPC's quests
- Talent prerequisites, totem timers, vendor prices in honor or badges, splitting a stack, and coin as a loot slot
- `RunScript`, without which `/script` and every macro body were silently inert

### Fixed - an answer of the wrong kind, which is worse than none at all
Every one of these sits behind a guard: `if ( classFileName ) then RAID_CLASS_COLORS[classFileName]`. The guard is the interface saying it already copes with the value being missing, so an answer that is merely *wrong* walks past it and raises a line later, inside a function that looks unrelated to the thing at fault.
- **The auction house never sent a search.** `QueryAuctionItems` raised on its own arguments before reaching the socket: the level boxes are handed over as the *text of an edit box*, and an empty one is `""`, which is not "absent" but "a string that will not convert". A raise inside a click handler is swallowed, so a search that never left looked exactly like one that found nothing
- **The guild roster and the who list died on their first online member.** The eleventh value is `classFileName`, a key, and this answered the numeric class id. A number is true, so the colour lookup found nothing and the next line read a field off it - taking `GuildStatus_Update` down and the whole roster with it. Only on the online branch, so a guild with everyone offline drew perfectly
- **The arena frames did not exist**, because `UnitClass` answered the string `"UNKNOWN"` for a unit it could not see. `ArenaEnemyFrame_OnLoad` guards for that and unpacks a class table anyway, so the addon raised at load - and an addon that raises at load is not degraded, it is absent
- **Every line of chat had a `0` in front of it.** Timestamps are held as the format to print them with and switched off with the word "none"; the fallback for a setting nobody has listed is `"0"`, which is a perfectly good format string that prints itself
- **Every row of an auction said "Your Bid"**, over the price it sits in front of, because the answer given was whether *anybody* held the high bid

### Fixed - the answer arrived after the question
This client's own windows read the model again on every frame they drew, so they collected a late answer without being told. An interface driven by events reads once. Each of these is a cache filled with nothing announcing it.
- **NPC dialog was blank.** Gossip carries its greeting as an id to be asked for separately, and the window was announced *before* the question was sent
- **Auction and vendor rows were "Item #41394" against a question mark**, and stayed that way: the rows carry an item id and nothing readable, and the names land after they are drawn
- **The unread-mail envelope never went out again.** Reading the last letter fired the event that redraws the *list*; the envelope answers a different one, which nothing fired
- **A hunter's ranged attack power never reached the character sheet.** Both attack powers were announced with `UNIT_ATTACK_POWER`, which this FrameXML registers and then handles nowhere

### Fixed - panels that were not there at all
A file that raises while loading is lost whole, so the fault reads as "that window does not exist" rather than "that window is buggy" - with nothing on screen and nothing in the log.
- **The spellbook**, from a guard path answering one nil where the success path answers six values
- **Inspecting another player**, from an include resolved against a path with the wrong capitalisation - the fallback for exactly that case existed and was pointed at a directory that does not exist
- **The debug tools**, for want of `getglobal`
- **The glyph panel drew in the corner of the screen with no close button.** Its only parenting happens inside `if ( name == "Blizzard_GlyphUI" )` on ADDON_LOADED, and the name was announced in the case the folders happen to have on disk rather than the case FrameXML compares against

### Fixed - laid out or drawn wrongly
- **Nothing with a scroll bar scrolled.** The wheel was hit-tested with the test written for the mouse, and those are two switches in WoW: the scroll frame template asks for the wheel and never for the mouse, so no scroll frame in the interface was ever found under the cursor
- **The talent tree was squeezed into the top third of its window**, cut off, and would not scroll - it had been made shorter than its own content. An anchor constrains both axes whether it means to or not, and the points bar's bottom edge was losing to the vertical centre that arrived with its LEFT and RIGHT anchors
- **Names, health bars and minimap markers drew through the bags and the auction house.** Both go into the same list, where the last thing added is on top, and the panels were going in first

### Fixed - a guard that asked the wrong interface
There are two interfaces in this client and only one of them is ImGui. Every place that wanted to know whether someone was typing asked ImGui's own flag, which is about ImGui's own fields and reads false for the whole time someone types into a box FrameXML draws.
- **Typing into chat did everything else as well.** `/logout` opened the quest log on the l and the social panel on the o, walked the character on the letters the movement keys sit under, sheathed the weapon on a z, and re-opened chat from inside itself on the slash - while the box it was all going into moved out from under the text, because each panel that opened re-laid out the frame beneath it
- The event path had this right all along and stops at the focused box, which is why it went unseen: everything above reads the key state directly, once a frame, and a poll is never in that loop to be stopped by it. The question has one home now and every path asks it there

### Fixed - the last thing standing on a stand-in
- **The battlefield minimap would not load** once the stand-in that answers for an unknown global was turned off. It addresses a frame the real client creates in C++ - the mini player arrow - with no guard, and unlike the world map's equivalent, which is made for exactly this reason, that one never was. So the only thing holding the addon up was a fake object
- With it made, the whole interface now loads with that stand-in **off**: no load errors, no addon failures, no login errors. That is the run worth trusting, because a stand-in keeps a file alive past a name nothing implements and hides that it was needed - `WOWEE_LUA_API_FALLBACK=0` is now written into the runner's own notes as the second way to run it

### Fixed - a bar drawn behind its own backing
- **A status bar's fill ignored the layer it asked for.** Twenty bars in the interface declare one - the cast bar asks for BORDER so that its own dark backing, which is BACKGROUND, stays behind the fill rather than over it - and all twenty declarations did nothing. The declaration is emitted as a call on the bar, a bar is a frame, and the method that receives it was a region method only, so every one of them fell to the no-op that answers for a name nothing implements
- The fill now sorts where the real client puts it: among the bar's own regions, in the layer it named. Found by turning on the call-time trace, which names the object that asked - the report on its own only ever said "SetDrawLayer", which is implemented and works, on regions

### Fixed - a workaround that outlived the thing it worked around
Something is missing, so a second place is written to cope, and the coping code explains itself in a comment - which makes it read as a considered decision for ever after. Then the gap is fixed and nothing goes back for the workaround, because nothing links the two.
- **Two scoreboard columns did nothing when clicked.** The sort refused damage and healing on the grounds that they were not parsed and read as zero for everyone. That had been true and had stopped being true; those were the only two headers in the battleground scoreboard that did nothing
- **Every player on that scoreboard wore a warrior's icon.** The packet carries no class, and the frame asks for exactly that case - `if ( classToken ) then ... else buttonClass:Hide()` - so a constant was not a safer default but a wrong one that looks like data
- **Every quest in the log drew a blank panel above its objectives.** The quest giver's own words are the third string in the query response, and the walk that fetches the fifth to get the completion line reads straight over it. The bytes were in hand and dropped
- **A quest that teaches a recipe showed no sign of it on the offer** - the details packet stopped three fields short of the reward spell, while the same row worked in the quest log, which reads a different packet
- **A failed quest read as unfinished.** The fail bit sits beside the complete bit in the same field, and only one of the two was ever read - so a timed quest that ran out looked exactly like one still running, and the tracker's branch for telling them apart could not be reached
- **A trainer offering the same spell at three ranks listed it three times, identically.** Neither the name nor the rank is on the wire; both are looked up by spell id, and only the name was being asked for
- Two comments corrected where they sat, because a wrong one that explains itself is worse than none: the completion line's, which said it was not parsed while the binding read it, and the vendor extended cost's, which said the same
- **The whole quest reward panel read as no reward.** Experience, honor, talents, arena points, the title and every reputation change were each a hard zero or nil, on one comment saying the client was not sent them. All are in the query response the log already parses - the reward XP is a QuestXP.dbc row indexed by the quest's level, the reputation an override in hundredths or a QuestFactionReward.dbc lookup - and the turn-in packet carries its own copy of the lot, three fields deeper than a first read of the layout suggests, which the offer parser's own test is what caught. Both the log and the offer now show what a quest actually pays
- **The character sheet's stat flyouts read "0.00%" for everyone.** Crit from Agility, spell crit from Intellect, every combat-rating bonus - dodge, parry, haste, defense, expertise, armor penetration - and health and mana regen from Spirit were each a constant, on a comment that the level-dependent conversion tables were not sent. They are the combat game tables (`gt*.dbc`) the client already ships, and the formulae are AzerothCore's own display path; each was checked exact against the tables in the headless harness before it landed. The armor-penetration line reused the same rating path, and defense rating now shows in the defense stat - a geared tank read the level cap alone before, with no sign of the rating that pushes it to crit immunity

### Fixed - a rating that read its neighbour
- **Every combat rating on the character sheet was off by one.** The interface's `CR_*` constants are one-based - `CR_DODGE` is 3 - but the player field array and the game tables are zero-based, and neither binding bridged the two, so the dodge tooltip showed the parry rating, defense showed dodge, and armor penetration fell off the end of the array and read zero. The conversion happens at the Lua boundary now, leaving the tables zero-based as the wire requires; the ImGui paperdoll, which called the accessor directly with zero-based indices, was right all along and is untouched

### Fixed - the interface using what it was given
- **The Send Mail tab raised before its frame was built**, so mail could be read and never written. An empty attachment slot answered no values at all, and the compose frame compares that count against one with nothing in front of it
- **The first character typed into any multi-line box raised** - the mail body, the macro editor, the guild information box. Nothing announced where the caret was, and the only thing that sets the field every one of those handlers reads is that announcement
- **The chat settings panel raised on its first colour swatch.** The interface passes a table where a colour's alpha belongs, which the real client accepts and this one refused
- **Autocomplete fought whoever kept typing.** It writes the completed name and highlights the part it added so the next character replaces it; with no way to select a run, typing "Thr" gave "Thrall" and the next keystroke made "Thralla"
- **A chat message with links ran out of room early.** The limit is in characters shown, not bytes held, and a shift-clicked item link is about sixty bytes for eighteen visible - so three of them filled a message that would otherwise have carried a dozen
- **A quest link in chat had no tooltip**, now that the log carries the giver's text
- Not done, and worth writing down because the first reason given for not doing it was wrong: the chat input border's middle section is declared to repeat and is stretched instead. That art is 32 pixels wide across a box of four hundred, and it does vary along its length, so the stretch smears something real. It stays undone because the interface has one shared sampler that clamps, and repeating needs a second one, a texture cache that knows which is which, and the surrounding plumbing - for a difference on a chat border that cannot be checked from here
- Four methods that answered nothing now answer: whether a frame is listening for an event, whether a tooltip is describing a given unit - which is the first line of the handler that colours a unit's name by reaction - stopping listening to everything at once, and clearing a box's typing history

### Fixed - the same field read two ways
- **Tilted doodads: reverted, still open.** Composing the doodad placement the way the building placement is composed followed from the two chunks sharing a rotation field - and on screen it was worse, so it is reverted. That is four permutations tried and four reverted; one step in that derivation is wrong and reading has not found which
- The trap that has caught all four: with no pitch and no roll the orders are *the same rotation*, and nearly every doodad stands upright - so any permutation looks right against a tree, and only a visibly tilted placement compared against a reference client can settle it. The test pins that, so the upright case cannot be offered as evidence again

### Fixed - a measurement taken between two moves
- **The on-screen objectives were missing, and nothing was wrong with the quests.** A frame's position was only ever written by the once-a-frame layout pass, so a frame anchored inside a handler measured as though it had never been placed - its own height, sitting at the origin. The interface anchors and measures in the same breath all over, because the real client answers a measurement whenever it is asked
- The quest tracker is the clearest case: it anchors each objective line under the one above and reads the edge it landed on to know how tall the block grew. Every read was zero, so the block had no height, so the tracker decided it had nothing to show, collapsed itself and disabled its own expand button. Nothing raised and nothing was logged - a tracker with no quests looks exactly like this
- Only what the answer depends on is resolved, not the whole tree: a loop that anchors and measures every row would otherwise turn one tracker update into hundreds of full passes
- The tracker is the case that was reported, and it was not the only one: **83 places across 31 files** move something and measure it in the same breath, among them the achievement rows (which gate their whole layout on a height read this way), the options panels, the calendar, mail, the bags and the friends list. `tools/framexml_measure_after_move.py` lists them
- **Every quest in the log wore its own number** - "26102 - Wolves Across the Border". The last value of `GetQuestLogTitle` is the developer switch that asks for the id to be *shown*, and it was being answered with the id, which is a large number and therefore true

### Fixed - a conversation that could not be moved to its own window
- **Splitting a whisper into its own chat window raised** and left the window empty. The copy walks the source frame's lines for one conversation and reads each back; the count ignored which conversation was asked for and answered every line, so the walk reached lines belonging to none, got no kind back for them, and indexed the chat-type table with nothing. Every ordinary line in the interface is one of those
- The values a line carries for the history - its id, its conversation, and the token saying what kind of chat it was - were dropped on the way in, so there was nothing to read back out. The token keeps its type now: it is a number and it is used as a table key, and one written down as text keys nothing there
- **A frame built in Lua was not told its own id.** A frame made that way is one of a numbered set and its handler finds the rest of the set through its id, so the new chat window looked itself up as `ChatFrame0` and found nothing. The frames built from XML always knew theirs

### Added - capabilities the client had and the interface could not reach
Each of these was already implemented and read by this client's own window, so handing the element over left it behind.
- **The flight map has a map behind it.** The node buttons are placed as fractions of a continent that was never drawn
- **`/who` prints its answer** when no panel is showing it, which is what `SetWhoToUI` is for
- **An auction sale's invoice** - the bid, the deposit, the house's cut and the other party - instead of the raw colon-separated body of the letter
- **Mana regen reads on the character sheet**, where every caster saw zero. The server sends both figures already computed - the rate while not casting and the reduced one during the five-second rule, with Spirit, Intellect, gear mp5 and any while-casting talent folded in - so the client reads those two fields rather than re-deriving a formula it lacks the auras to compute. The pair are private unit fields the client had never mapped; their WotLK offsets are pinned by a test so a name that stops matching the field enum fails loudly rather than silently reading zero

### Settings - one screen, and the controls on it doing something

The client used to keep its own settings window beside the game's. There is one
screen now, the game's, and the client's settings are rows on it.

Behind that, an audit of every control the panels declare. **69 of the 198
saved a choice and changed nothing**: the box moved, the value was remembered,
and the client went on as before. That number is 1.

- **Controls for things this client cannot do are gone**, and two whole pages
  with them - Voice Chat and Stereo 3D, where every control was for a feature
  that is not here. They were greyed with an explanation first, which is still
  a row to read and skip past
- **Every CVar was saved on exit and never applied again**, so a settings file
  full of choices did nothing on the next login
- **The picture settings mean what they say.** View distance covers what the
  engine can actually draw rather than stopping at the original client's limit,
  ground clutter draws the grass the distance it names, and particle density,
  weather detail, environment detail, texture filtering and shadow quality each
  thin or sharpen the thing they are named after
- **The gamma slider sat past its own maximum** and drove the screen to black
- **The interface scales to 2x**, for a screen across the room, with a
  confirmation on a timer so a scale that cannot be read can be undone
- **One control per setting.** View distance, camera distance and camera
  following each had two, the client's and the game's, disagreeing
- **The Combat Text panel's six filters** choose which numbers are drawn
- **Nameplates answer the Names panel**: totems, pets and guardians as separate
  categories, player titles, guild names, your own name, class colour, and
  plates kept off one another unless overlap is asked for
- **Chat has its spam filter and its mature language filter**, and the Guild
  Recruitment channel joins when it is ticked
- **Sound stops when the window loses focus**, and zone music can loop

### The world - things that could be done and were not

- **Dropping an item on a player opens a trade** with it
- **An item that needs a target waits for one** instead of being used on the
  player, and the cursor says so
- **Charge range is measured to a creature's edge**, not its centre, so a
  charge at something large no longer reports it out of range
- **The world's trigger creatures** were drawn, targetable and given health
  bars; they are scenery again
- **A dropped connection** says so in large letters and returns to the login
  screen, rather than leaving the player standing in a world they have left
- **The mount button dismounts** rather than dismounting and remounting
- **No slope can be climbed** now that the limit is applied to the ground
  itself, with a command to lift it for testing
- **Professions get their own spellbook tab** instead of filling General
- **Exit Game closes the program.** It asked the server to log out first and did
  nothing at all when that was refused, when there was no connection, or when a
  logout was already running

### The picture

- **Doodads drew more than twice as far as the ground they stand on**, which is
  what put trees in the sky over nothing
- **The night sky's stars** are drawn as points rather than a magnified texture
- **Distance fog** has a slider of its own and takes the colour of the sky it is
  seen against
- **The sky strobed** because "hellfire" matched the token for a flame, so the
  skybox was treated as a brazier and given a flicker
- **Every creature drew at its model's own size**, ignoring both scale fields
- **Authored collision geometry was discarded** by a guess about the model's name

### Sound

- **Picking an item up sounds like the item**, and the sounds the interface asks
  for are named rather than guessed at
- **The world-entry jump scare** was eight menu-open sounds arriving at once
- **109 wav files were loaded every session and never played** - jump and
  landing vocals with no way to be heard, a guild vault bank with no way to be
  asked for, and seventy player vocal samples

### Checks

The sweeps under `tools/` grew a rule: each must report how much it looked at,
because a matcher that has gone blind reads exactly like a clean tree. Four were
pinned at zero and could not tell the difference. Two new ones watch the
settings: one for a control whose CVar nothing reads, one that opens the
interface and confirms every control this client removes is actually gone.

## [v2.0.40] — 2026-08-08

Non-interface fixes — floor collision, chat, and liquid rendering — with no
dependency on the original-interface work. Most are backported from the
`framexml-ui-transition` branch; the slime rendering fix is new here.

### Fixed
- **Undercity's slime stopped moving in squares.** The magma/slime surface drove its flowing motion from value noise — one scalar per integer grid point — whose features sit square on the world grid, so up close the canal ooze churned in visible tiles. It now flows on gradient (Perlin) noise with each octave rotated so no two lattices align: a fractal swirl instead of a grid. Same scales and speeds, so the colour and glow are unchanged
- **Channel chat crashed on every line.** `CHAT_MSG_CHANNEL` was fired with only the message and sender, but a channel line is read positionally and `GetColoredName` builds `"CHANNEL"..arg8` — the nil channel index raised and tore the handler down, so nothing in the channel drew. The event now carries the full positional vector: the index looked up in the joined-channel list, numeric slots as numbers so a comparison does not raise, and the guid slot empty so class-colouring skips cleanly
- **The player model no longer flickers on and off every frame in Undercity.** The camera hid the player when the collision-squeezed distance dropped under the first-person threshold, and the renderer's visibility hardening forced it visible again in third person — the two wrote opposite values every frame, churning the model and its attached weapons. Hide on first-person *intent* (the zoom target), not the squeezed distance
- **An Undercity elevator no longer drags the player between two heights.** A WMO transport is registered as an ordinary instance so it renders and a rider stands on its deck, and the floor query iterated every instance — so as the elevator swept through the player's position its deck kept entering and leaving the floor candidates, at the elevator's own cycle. Transports are now skipped in the static-world floor query; the deck still reaches a rider through the dedicated instance query
- **The player is no longer kicked up to terrain height inside a building.** When the WMO floor query briefly found nothing, the pick fell back to the outdoor heightfield — the roof far overhead. Inside an interior WMO group the heightfield is meaningless and is now vetoed, so a momentary gap holds near the last floor instead of teleporting the player to the surface
- **An M2 doodad no longer drops the player through the floor.** An M2 collision surface well below a valid WMO floor is *beneath* that floor — a decoration or base under the walkway — but it won the pick and dropped the player ~6m. When a WMO floor is present, an M2 floor more than 1.5m below it is rejected
- **The player no longer walks out over terrain the artist cut away.** The Gadgetzan stairwell — and cave mouths, sunken entrances — is a hole marked in the terrain and skipped by the mesh builder, but `getHeightAt` interpolated straight across it and returned a surface at the player's feet that beat the real floor below. The hole is answered per quad now, dropping the terrain sample only when a WMO floor is underneath to take its place

## [v2.0.38-preview] — 2026-08-05

### Fixed
- **A rejected teleport left the server discarding every movement packet after it.** `handleTeleportAck` refused any teleport whose destination looked "near origin" on Eastern Kingdoms and returned without acknowledging it — and an unacknowledged teleport means the server drops all movement from that point on. The test was wrong twice over: canonical coordinates swap x and y, and the box it drew covered Southshore
- **A creature that failed to spawn for five seconds was lost for good.** The spawn queue retries for a five-second window and then abandons the entry, and nothing ever asks again — the server does not re-send an object already in range. Walking out of the zone and back is what made them appear, which is why they turned up on zoning and not before
- **The minimap zone name came from the server's last announcement.** `SMSG_INIT_WORLD_STATES` is sent when the server notices a zone change and at no other time, and the label read that first with the terrain under the player only as a fallback — so it stayed on the last announced zone while the player walked out of it
- **The client no longer switches talent spec on its own say-so.** Switching spec is a spell cast, not a message: AzerothCore reads `CMSG_SET_ACTIVE_TALENT_GROUP_OBSOLETE` and does nothing, and what moves a player between specs is a spell effect cast at themselves. This sent the dead opcode and then set the active spec locally anyway, so the client believed it was on the second spec while the server had never heard of it
- **Hiding your helm no longer leaves you bald wearing nothing.** The world geoset build asked whether a helm is *equipped*; the show-helm toggle answers whether one is *shown*. So the branch that drops the hair scalp and fits the bald cap went on running with no helm over it
- **The breath bar goes away when it refills.** Surfacing does not stop the timer — the server sends one update and then nothing until its own counter reaches full seconds later — so the bar sat at a hundred percent until the stop arrived
- **The action bar redraws when it changes.** `ACTIONBAR_SLOT_CHANGED` was fired with no argument from two of its three sites, and the button reads `arg1 == 0 or arg1 == tonumber(self.action)` where zero means every slot. Nil matched neither, so not one button redrew — including when the whole bar arrived from the server
- **A quest that progresses can be auto-watched again.** `QUEST_WATCH_UPDATE` was wrong at all three sites: two carried nothing and the third carried a quest id where the interface reads a quest *log index*, which it hands straight to `GetNumQuestLeaderBoards` and `AddQuestWatch`
- **`CVAR_UPDATE` carries the CVar's label, not its name.** The two are different spellings of the same setting and FrameXML uses both two lines apart, so firing the name meant every consumer compared a camelCase name against an upper-case label and took the other branch — silently. The health and mana numbers on unit frames never appeared or disappeared, the free-bag-slots count never switched on, and the target and focus cast bars never followed their setting
- **The battleground scoreboard read a row no server sends.** A battleground's per-player row and an arena's are two different shapes and the type byte at the top says which follows; this read one that was neither, taking a team byte from the arena shape and then the battleground's four counters. Everything after the guid was off by a byte and damage and healing were skipped entirely, which is why both always read zero. The end-of-match flag and the winner were read *after* the rows, where there is nothing left to read them from. A battleground row carries no team, so the scoreboard no longer groups or colours by a field nobody fills
- **Accepting a summon sent one byte where the server reads nine.** The reply carries the summoner's guid and the accept flag; the flag alone left the packet short and the server discarded it, so accepting did nothing and the offer expired
- **Every guid in the equipment-set family was read and written flat** — all twenty-one. A packed guid is a mask byte followed by only its non-zero bytes, so reading eight raw bytes put every field after the first at the wrong offset, and saving, equipping and deleting a set all sent packets the server could not parse
- **An achievement's progress counter is a packed guid too**, and reading it as a plain 64-bit value left every counter wrong and no criterion drawing a progress bar
- **The quest log and the quest-giver marks survived a character switch.** Logging out to the character list and back in on someone else kept the previous character's quest log, its pending queries, and the marks over every NPC
- **Ten chat types the client could not name.** The event name is built from the type byte, so a value missing from the enum is a line of chat that never appears — no error, nothing in the log. The whole run between LOOT and the battleground block was absent
- **Destroying a stack means the whole stack.** A count of zero was coerced to one, and zero is how the wire says "all of it"
- **A portal guard that never expired blocked the way back in.** The hold that stops a player bouncing straight back through a return portal is released when they leave the trigger, and the staleness escape hatch could leave it held
- **The game clock has one unit, and the sky reads it.** `SMSG_LOGIN_SETTIMESPEED` carries the same packed bitfield the guild date does, and it was stored raw under a comment calling it seconds since epoch
- **One reading of the packed date, and it is the server's.** The guild creation date is one `uint32` of bitfields; this read a day, a month and a year as three separate `uint32`s — twelve bytes where four were sent — so the date was nonsense and the member and account counts after it were read from the wrong place
- **An elevator keeps the yaw it was placed at.** `registerTransport` took no orientation, so every transport began at identity and had whatever the spawner placed discarded on the first tick
- **Elevators are not airships.** Entry and displayId are different numbering spaces and the transport model override mixed them, so three GameObject entries read as displayIds matched nothing
- **O opened the social window and would not close it again.** The guard read `WantCaptureKeyboard`, which is true whenever any ImGui window wants the keyboard — and opening this window is what gives it focus, so the key that opened it could never close it
- **Instances the buffer had no room for are no longer drawn.** The vertex shader read past the end of the instance SSBO hundreds of times a frame and the device was lost seconds later
- **No WMO group is dropped for any reason.** Buildings disappeared from angles that had no business hiding them: distance culling had been turned off years ago for the same complaint, and the test ran whether the flag was set or not
- **One clock, so a cooldown sweep is drawn where it belongs.** `GetTime` and the application each fixed their own origin on first call, and the two differed by whatever separated those calls
- **Three bootstrap constants had values the game does not use.** With the original interface not loaded they are the only values there are, so a wrong one stays wrong

### Added
- **Interacting with a game object dismounts.** Opening a chest or gathering a node puts a player on foot in WoW, and staying mounted left the server refusing the actions that check for it
- **The pet's name is asked for**, rather than left to whatever the creature template calls it
- **`START_LOOT_ROLL` carries the countdown** the packet already held, so the roll window's timer bar has a length
- **`CONFIRM_BINDER` carries the innkeeper's name**, which the question is asked with
- **`-DWOWEE_SYSTEM_LUA=ON` links an installed Lua 5.1** instead of the vendored copy, which is what a distribution package usually wants. Off by default, so which interpreter a build links does not depend on what happens to be installed. It must be 5.1: configuring stops with a message rather than linking a later one, which is not redundant with the version handed to `find_package` — that is a minimum, and CMake's own `FindLua` reports a 5.4 install as satisfying it

### Changed
- **The top-level `CMakeLists.txt` is 1428 lines rather than 2134.** The command-line tools and the packaging rules moved to `cmake/Tools.cmake` and `cmake/Packaging.cmake`, verbatim and included from the same scope; both trees generate the same 2190 targets
- **glm is linked once, on the target every test links.** There were thirty copies of the same per-target block, each added because one platform's CI broke — glm's include path arrives with an imported target rather than any directory the tests file lists, so a test that reaches `<glm/glm.hpp>` through a chain of headers compiles anyway on Linux and fails on macOS. Twenty-six of the thirty also checked only `glm::glm`, with no branch for the header-only target GLM 1.0 exposes

## [v2.0.37-preview] - 2026-08-02

### Fixed
- **A broken script no longer takes the client down.** Lua errors were reported by firing `UI_ERROR_MESSAGE`, which is itself a Lua event that `UIErrorsFrame` listens for - so reporting an error ran script, and when that script errored it was reported the same way, recursing through both stacks inside a single frame until the process died. Because it died with drawing in flight, what survived in the log was a Vulkan device loss, which sent the search into the renderer for a fault that was never there. Errors now go to a path that shows them without telling any script, and event dispatch refuses to nest more than eight deep
- **Flights to anywhere but the next stop work.** Two separate faults: `CMSG_ACTIVATETAXI` carries only a source and a destination, so the server had no single path to answer with and the request timed out; and the route was worked out by a second search of the flight graph that included nodes the player had never visited, which the server refuses outright on the first one it does not recognise. Multi-stop routes are sent whole, and are built from the same discovered-node search the quoted price already came from
- **Turning shadows off no longer loses the device**
- **Casting a spell on yourself no longer turns you around**
- **A long flight path is no longer rejected for its length**, and a rejected one says why
- **Arriving in the world during a flight no longer returns the player to where they logged in**
- **The interface fonts are found whatever the case the install spells them in.** Four fixed spellings were tried, so a directory written `Misc/fonts` matched none of them and the built-in face was kept - reported at a level the log does not carry, which left wrong-looking text and no reason anywhere. Every way this can fail is now a distinct warning
- **Texture uploads no longer share one fence across two queues**, and finished batches are retired every frame rather than only while terrain is streaming

### Changed
- **The client's interface is drawn in the game's own typeface.** FRIZQT is loaded at fifteen points and added first, so it is the face ImGui uses for everything that does not ask for another - close enough to the metrics the panels were built against for their layouts to survive. The five faces stay registered at eighteen points for the widget renderer, which asks for them by name. This reverses the previous release's fix, which kept the built-in face as the default

### Fixed
- **Loading the original interface no longer covers this one.** `WOWEE_LOAD_FRAMEXML=1` builds a hundred of Blizzard's frames, most of them still half-supported, and every one of them was drawn on top of the client's own. They now appear only for the elements named in `WOWEE_FRAMEXML_UI`, so loading it to exercise the parser leaves the interface you were using on screen

## [v2.0.35-preview] - 2026-08-01

### Fixed
- **The client's own interface keeps its own font.** ImGui draws with whichever face is added first, so loading the game's typefaces made FRIZQT the default for every panel this client draws, at eighteen points - larger text and different metrics than the layouts were built against, on startup, whether or not the original interface was being loaded

## [v2.0.34-preview] - 2026-08-01

### Original interface (FrameXML)
- **The interface draws its own art.** Batching the widget renderer's texture uploads left a batch holding only ImGui textures looking empty to both ends of endUploadBatch, so the command buffer carrying every copy was freed unsubmitted and every image stayed blank while rectangles and text drew normally. Staging allocated with plain Vulkan calls is now handed to the batch and freed once its copies have run
- **The interface is laid out in its own units.** FrameXML is authored against a virtual screen 768 units tall, so a frame is the same apparent size on every display; treating those numbers as pixels drew it at half size on a 1528-tall window. The tree lays out in units and the renderer converts once, with the cursor making the same trip in reverse
- **UIParent fills the screen.** It was created with no anchors, and an unanchored frame falls to the centre-on-parent default with no size - so everything hanging off it, including FrameXML's own UIParent, inherited a zero-size box in the middle of the screen
- **Type is drawn in the game's own faces** - FRIZQT, MORPHEUS, SKURRI, ARIALN and FRIENDS - at the size, colour and outline FrameXML's 42 font objects specify, rather than one built-in face at a guessed size
- **Sliders drag, cooldowns sweep and edit boxes take text.** GetTime, which all three need and nothing had implemented, answers from one clock shared with the renderer
- **All three mouse buttons reach the interface**, gated on what each frame registered for, which is how a context menu opens on a unit frame and not on a plain button
- **The whole original interface loads.** All 139 files of Blizzard's own FrameXML - 13 Lua and 126 XML - build against this client's widget tree in around 380ms, behind `WOWEE_LOAD_FRAMEXML=1`. It was 67 files failing and a client frozen hard enough to need killing
- **CreateFrame applies the template it is given.** The fourth argument was ignored outright, and that is not a missing feature so much as a trap: OptionsList_OnLoad makes one button, divides the list's height by that button's height to decide how many fit, and loops to the result. No template means no size, a height of zero, and a count of (h-8)/0 - which Lua computes happily as infinity. The loop then created frames under fresh names until memory ran out
- **A template that inherits another applies it.** The emitter returned before `inherits` was ever read for a virtual frame, so 217 of FrameXML's 296 templates arrived without the base they are built on
- **`parentKey` binds a region to a field on its owner.** 242 declarations across 31 files, every one of them nil, and FrameXML's handlers reach for them constantly - QuestHonorFrameTemplate's OnLoad opens with `self.icon:SetTexture(...)`
- **A frame's `id` exists.** 848 declared across 57 files with no `GetID`/`SetID` behind them, and FrameXML concatenates the result straight into a name: `_G["PartyMemberFrame" .. self:GetID() .. "PetFrame"]`. It is set before any template runs, because a template's children load while the template is being applied
- **Button art declared outside a Layer is created.** `<NormalTexture>`, `<HighlightTexture>`, `<ButtonText>` and their siblings were ignored; HighlightTexture alone appears in 62 files. The setters take a file path as readily as a texture, which is how LoadMicroButtonTextures uses them
- **A scroll frame's `<ScrollChild>` is built**, and handler arguments have their real names - `OnVerticalScroll`'s body opens with `scrollbar:SetValue(offset)`, which was nil on every scroll frame in the interface
- **`$parent` skips unnamed frames to the nearest named ancestor**, and a frame loads once when it is finished rather than once per template it is built from
- **The missing-API stand-in answers methods, not data.** FrameXML guards its optional frames properly - `if (prefixText) then prefixText:GetText()` - and a stand-in that answers everything makes the correct check worse than no check. Widget methods are now enumerated rather than guessed at, because measurement showed methods and data cannot be told apart by shape: of the 307 method names FrameXML calls, eighteen read as nouns
- **A runaway script costs one file rather than the session.** The load runs on the main thread during world entry, so a script that will not return freezes the client until the server drops the connection. A wall-clock deadline aborts it and names the Lua line it was on
- **Errors carry the Lua call stack.** An error says where it happened; the interesting part is nearly always how it got there

## [v2.0.33-preview] - 2026-08-01

### Transports
- **Ships sail bow-first.** Facing was pinned to whichever orientation the server last reported - a berth heading - and held there for the whole voyage while the position ran along the route underneath. That field is set by every server update, including ones for a ship the client animates itself, and it was taken as authoritative regardless. It is authoritative only while the server is also driving position; when the client owns the animation it owns the phase, and facing comes from the route
- **Every hull's bow is at model -X, so they all take the same correction.** The table said the opposite and then listed the icebreaker and the night-elf ferry as the two exceptions - exactly inverted. Measured two ways across every .wmo under World\wmo\transports: the hulls taper to a point at -X and stay blunt at +X, and the icebreaker is a paddle steamer whose paddlewheel, which belongs at the stern, sits at x=+36.3 on a hull spanning -60.7..+50.1. The table could never have been right, because it was fitted while facing came from a frozen server yaw rather than from the route
- **A docked hull lies on the chord through its berth.** A route turns as it passes its dock - the Maiden's Fancy comes into Menethil 26 degrees off the bearing it leaves on - so taking the arrival leg alone parked it half that turn out of true, enough to walk the gangway off the plank
- **Transports run on the server's route clock.** A WotLK MO_TRANSPORT publishes its period and how far through it the hull is, as a fraction of 65535. Neither field was read, so the client animated on a period it worked out from distance over speed; when that came out short, the ferry lapped its shore until the server's schedule caught up. This syncs the cycle, not yet the position within it
- **A cross-continent boat waits at the pier between crossings** rather than ferrying its shore over and over. Each map's slice is animated on its own and was sized from its own nodes alone; it now measures the whole route and spends the difference held at the dock
- **The 180-degree correction was measuring nothing.** It compared the canonical velocity against (cos s, sin s), where a server yaw points along (sin s, cos s) - the two components swapped, a reflection rather than a rotation. A transport facing exactly along its travel scored sin(2s), which is -1 near a heading of 135 degrees, so correctly-oriented ships were flipped purely on which way their route ran
- **Sails and paddlewheels are on the ships.** They were being drawn at the world origin: WMORenderer::setM2Renderer is declared and was never called, so every path that moves or destroys a WMO's child doodads sat behind a null pointer. Static world doodads were unaffected, because terrain streaming places those itself
- **Each ship gets its own doodads.** M2 instances are deduplicated on model and position, which is right for the static world and wrong for children created at the origin and moved into place by a parent - every ship of a class was handed the first one's sails, and whichever hull unloaded first destroyed them for the other. The same collapsed thirteen barrels in a hold into one
- **A docked ship's machinery stops.** The animation was set once when the doodad spawned and never revisited, so the Kraken's paddlewheel turned while the ship sat at the pier
- **A rider can get off.** Boarding somewhere the deck query never succeeds - a gangway belonging to the pier rather than the hull - left a hold engaged that discards walking motion and reapplies the boarding offset every frame. The character ran on the spot, could not walk far enough to trigger disembark, and so could not leave. Stepping ashore onto the dock also kept them attached: the disembark footprint is larger than any hull by design, and losing the deck underfoot is what actually tells ashore from aboard
- **Zeppelins stopped flying one another's routes.** The fallback returned the first usable id in a candidate list for the whole display family, and below it a last-resort branch handed out the first moving path in an unordered map

### Mounts & Pets
- **Dismounting no longer strikes a pose.** The mount display field keeps its old value for a few frames after the request, and that was taken at face value and re-mounted the player seven milliseconds after they got off. The restored value then made the server's own dismount read as transient and get discarded. The mount blinked off, back on, and off again over about two hundred milliseconds, with the character caught holding the seated rider animation
- **A rider on a moving boat sits on their mount.** The seat position is smoothed to damp bone jitter while sitting still, and the branch that snaps instead keys off movement input - but a player standing on a boat presses nothing while the world carries them. The filter trailed them by its own time constant, two yards at ferry speed, swinging to one side as the hull turned. It now asks whether the seat is moving in the world rather than whether the player asked it to
- **Pets can be dismissed.** The action field of CMSG_PET_ACTION is a pair, not an id: the high byte says what kind of action it is. Dismiss packed action 0 under the command type, which is COMMAND_STAY - the pet planted itself. Four callers each read the field differently; one had the type and action swapped, another sent a bare 1..6 with no type byte, and the bar labelled slots off a numbering that does not exist on the wire
- **Companions can be dismissed by pressing them again.** They have no aura, so nothing appears in the buff bar to right-click, and pressing the spell only ever summoned. CMSG_DISMISS_CRITTER was in the opcode tables with nothing sending it

### World & Movement
- **Ironforge stops emptying out at doorways and hallways.** Portal culling seeded its walk from one position while testing every door against another's frustum - the camera and the character are in different rooms in a doorway, and neither is reliably the right place to start. It now seeds from both, which can only add groups. Ironforge showed it worst because exterior groups are seeded unconditionally, and it has almost none
- **Stairs leading underground can be walked down.** The terrain-penetration rescue pushes a player back to the heightfield when their feet end up beneath it, and a stairwell cut into a keep passes under that surface within a step or two, so each step down was undone. A floor already resolved by grounding that sits below the heightfield and at the feet now settles it
- **Landing a taxi flight at Booty Bay no longer throws the character under the structure.** The clamp probed for a floor at forty above the player, and the player is what the clamp rewrites every frame - so the deck was found only from far below it, and snapping onto it lifted the probe out of range. It flip-flopped between the deck at 36.5 and the terrain at 4.5 twelve times, and abandoned the player wherever the last frame landed
- **The world map opens on the zone you are in.** It worked the zone out from geometry: of the WorldMapArea boxes containing you, the one you sit deepest inside. Those boxes are axis-aligned rectangles around irregular zones and overlap heavily, so it opened on zones you were merely near. The server sends the zone id and the client already tracked it for other things

### Items & Mail
- **Mail shows who it is from.** The sender was rendered from a field that was never populated for player mail
- **Sorting bags merges partial stacks** before ordering them, so two half stacks become one
- **Disenchant can pick the item it works on.** The spell's target flags mark it as needing an item, which nothing acted on

## [v2.0.32-preview] - 2026-07-31

### Water
- **The water's edge has a shoreline.** A wet-sand band that darkens what is under it, sediment that moves with the surf, a swash line that runs up the beach and back, foam that rides the water instead of sitting still in world space, and spray thrown off the advancing front. The foam is broken up by cellular octaves at rotated, non-multiple scales with a jittered threshold, because thresholding Worley cells near their centres puts a dot in every cell and makes the lattice itself the pattern - which is the grid that was visible before
- **The ocean fades into the horizon haze** rather than ending on a hard line, and the wave fronts are phase-warped by noise so the generator's pattern stops reading as bright parallel lines at distance
- **Water churns where you move through it.** Wading lays down froth underfoot; swimming leaves a V wake off the shoulders whose arms open with distance behind. Points age out and spread as they go, and carry a bounding circle so every water pixel outside the trail rejects them in one test
- **Spray is drawn on top of the water instead of underneath it.** Water moved into a pass of its own so the refraction copy could be taken before it, which left the swim effects recording into the scene pass that now runs first - shallow water hid the droplets partly, the deeper water you swim in hid them completely. The wading spray also never spawned at all: it shared an accumulator that the swimming branch zeroes on every frame it is not swimming, so a 30/s rate could only ever reach 0.5 in a frame
- **Crossing the surface sweeps a waterline across the view** instead of the whole scene flipping at once. The line is anchored to the projected horizon rather than the middle of the screen, and the tint no longer gives out past 15 units down - the depth query's default vertical reach was rejecting the surface once you were deeper than that, so the scene snapped bright at a fixed depth
- **Refraction no longer feeds itself.** The scene copy the water samples was being taken from the finished frame, so a moving object left one sharp copy per frame - a train of ghosts - and the brightness compounded through the loop. The copy is now taken before the water draws and at half resolution

### Movement & Swimming
- **You no longer sink through hills.** Floor selection rejects any surface more than 0.60 yards above the feet as unreachable, which at the steepest walkable slope covers a mounted player for about 1/40th of a second - a 20 fps frame rises 0.83 yards and the terrain being climbed stops counting as ground. From there it compounds, because falling puts the feet further below the surface. Outdoors the heightfield has one surface per column, so feet below it are pushed back out, guarded against everything legitimately built underneath: WMO and M2 floors probed from the player, and hole-cut chunks, which is how a cave mouth is opened
- **Swimming holds its depth** instead of being pulled to the surface, and holding space keeps ascending rather than rising for a moment and stopping
- Walking out of water no longer stutters: both swim checks decided from a single depth, so a character at the boundary flipped state every frame, restarting the locomotion animation and sending a START/STOP pair each time

### Character & Equipment
- **Helmets go on the head.** All three paths - your character, other players, NPCs - attached head gear at M2 attachment 0, which is the shield mount, falling back to 11 (the helm) only if that failed. It never failed. Detaching 0 on an equipment refresh was also dropping shields
- **Your own character wears a helm at all.** The local appearance path had no head slot: six attachment calls, all weapons. Head-model resolution - race and gender suffix, base fallback, suffixed texture - now lives in one place that all three paths call
- **A circlet leaves your hair showing.** Hair was hidden for any head item, so a tiara left the character bald with nothing visible. ItemDisplayInfo points at a HelmetGeosetVisData row per gender, and the row crowns and circlets use is all zeroes where a plate helm's is not. The columns holding those references move between the 23-field and 25-field builds, so they are found by asking which columns reference the visibility table
- **Show Helm works.** It flipped a bool, sent the packet and printed a message; nothing read the flag
- **Facial features exist.** CharacterFacialHairStyles' geoset columns were read at 3, 4 and 5, which hold a constant per race in every copy of that DBC here - Draenei rows read 2010429269 on every variation. Truncated and offset they name geosets no model has, so no character had a beard, tendrils or earrings. The variants are at columns 6 to 8. The clamp that forced each channel to at least 1 goes with them, since zero means the channel has no feature
- **A face overlay authored at a different resolution than the body is fitted to its region.** The only resizing was a whole-factor upscale, so an overlay larger than its region was pasted at its own size across the regions next to it. Mismatched art sets are now reported
- A character whose appearance the data cannot draw takes the nearest face rather than none, and says so - character creation offers an unverified 0..9 range whenever its DBC scan comes up empty, and those numbers are backed by no CharSections row

### Targeting & Interaction
- **A corpse no longer outranks the living player standing on it.** A dead creature is still a UNIT and still answers isHostile(), and hostiles are selected ahead of everything; failing that, a body at ground level is nearer the camera than a player's hit sphere a metre up. The living now rank first, and a corpse stays selectable only when nothing alive is under the cursor
- **Fishing schools cannot be right-clicked empty.** They are fished, not opened. Clicking one sent CMSG_GAMEOBJ_USE and, while the object's metadata was outstanding, a CMSG_LOOT - which the server answers with the hole's loot
- Left-click targeting, the right-click world picker and the hover cursor shared one ray picker instead of three copies. The hover copy had already drifted: it had no critter case, so the hand cursor appeared over a sphere three times the size a click would test
- Warrior Charge rejects game objects and corpses, and quests marked complete can be abandoned

### Combat & Spells
- **Casting at a target actually faces it.** The renderer holds the character's yaw and the game side holds canonical yaw, and the frame loop converts render to game every frame - so a facing set only in the packet is undone before anything with a cast time completes, and the server re-checks the arc against the restored heading. Smite reported the target as not in front while the character plainly faced it
- **The conversion between those two was a mirror where it should be a rotation.** Render yaw is canonical plus 90 degrees, which falls out of the swap in canonicalToRender and the atan2(-dy, dx) canonical convention; it was written as 180 minus, which agrees at exactly one heading. Every user of the pair was wrong together, so nothing looked amiss until a value crossed to the server
- **Heals and buffs fall back to you when nothing friendly is targeted.** A heal and a nuke share an effect id and can share a school; EffectImplicitTargetA is what tells them apart. Spells that take either target, like Dispel Magic, are left alone
- Pressing the mount you are riding dismounts you instead of dismounting and immediately remounting

### Items, Mail & Bank
- **A priest robe read as a cloak.** The item query layout is guessed from the bytes, and it decided on InventoryType alone. On a server without BuyCount that read lands on AllowableClass, and Priest-only is 16 - INVTYPE_CLOAK. Both readings are now scored across several fields, with BuyCount itself breaking the tie: it is how many the vendor sells at once, and a layout read one field short puts a price there
- Mail attachment slots match what the realm's packet can carry - Vanilla writes a single item GUID, and the compose window offered twelve regardless, sending the first and leaving the rest in your bags without a word. Attached stacks show their size
- Each bank bag can be sorted on its own; sorting the whole bank pools everything into the main slots, which empties a bag being kept as a category

### Rendering
- **Rigid props stopped swaying like trees.** Foliage tokens are matched as substrings because model names run words together, so "thorn" inside Stranglethorn made every troll ruin sway - along with "corn" in Corner, "hops" in ShopSign, "tree" in StreetSign, "crop" in Outcrop and "herb" in Herbalism. Names are head-final compounds, so the match ending furthest right decides: StranglethornRuins is a ruin while DustwallowTree is still a tree. 73 models stop swaying and no plant loses its wind
- **Forges are solid, and so is Ironforge.** isForge matched the city, so all 64 of its doodads had every batch forced to additive - benches, statues, cliffs, elevators. A forge is now a forge only when the name ends on it, and the additive override applies to the flame cards rather than the whole model, which is mostly masonry
- **Vertex explosions on creatures.** Bone indices were declared signed and read as such in the shader, so a bone index above 127 became negative and flung vertices across the world
- The UI draws in its own single-sampled pass rather than being multisampled and refracted through water
- NPC speech bubbles resolve $-tokens the way the chat log does

### Performance
- **Terrain streaming no longer stalls.** A single WMO took 158 ms against an 8 ms budget, 81% of it in group upload. Groups and textures now upload incrementally across frames, and one model per step
- M2 instance creation is bounded by time, its instance storage reserved so growth cannot stall a frame, and the bone seed found by lookup rather than scanning every instance
- Transport WMO uploads spread across frames; the login background decodes off the main thread

### Stability
- **Quitting no longer crashes.** The deferred-destruction drain added to WMO shutdown landed inside the `if (!vkCtx_)` early return, calling through the pointer exactly when it was null
- Renderers drain their deferred destruction while their own descriptor pools are alive, which closes a 426 MB shutdown leak across roughly 63,000 allocations
- **Incremental WMO loading dropped a group at every budget break.** It marked the current group done before deciding whether to stop, so Stormwind - 286 groups against a 6 ms budget - lost around 22 of them, interior floors past a doorway among them. Every non-empty group is now checked for before a model is published
- Water footsteps point at sounds that exist: the WATER surface was built from a naming convention that is real for Stone, Dirt, Grass, Wood and Snow but has no Water variant in any archive, and the movement sounds pointed at a folder that does not exist

## [v2.0.31-preview] - 2026-07-24

### UI
- **Auction listings show the item's rolled random property.** An auction carries the "of the …" suffix separately from the item template, so browse-tab tooltips rendered the base template only - a Bear's suffix looked identical to no suffix at all, and there was no way to tell what you were bidding on. Tooltips now fold the auction's random property and suffix factor into the same instance-aware view the bags use, so the Strength, Stamina and secondary-stat bonuses read the same in the auction house as they will in your inventory

### Platform
- **Holding a key on macOS opened the accent chooser instead of repeating it.** SDL2 leaves text input enabled for the whole session, so AppKit routed every keystroke through `NSTextInputContext` - and A, S, E and the other letters that take diacritics popped the press-and-hold menu over the game rather than moving the character. Mac builds now register `ApplePressAndHoldEnabled=NO` before `SDL_Init` brings up NSApplication. It lands in this process' registration domain, so nothing is written to your saved preferences

## [v2.0.30-preview] - 2026-07-24

### Rendering
- **Brightness is a true multiply again, and no longer blows out over water.** The multiplicative overlay (scene × brightness, instead of a lerp toward white) had to be reverted once because water refraction samples a scene-history image captured from the final swapchain, which already has display brightness baked in - re-applying it each frame fed back through that temporal capture and diverged, where the old white-lerp had merely converged. The brightness factor is now passed to the water shader and divided back out of the refraction sample, so refraction sees the un-brightened scene and the display gets a real multiply. This also fixes the latent inverse, water slowly creeping to black
- **FSR3 frame generation creates its upscale context.** "Path C upscale failed rc 3" was the AMD FFX Vulkan backend failing to build its compute pipelines: the device enabled `shaderFloat16` for fp16 math but not the 16-bit *storage* features the SDK's shaders need to pack fp16 into buffers. `storageBuffer16BitAccess`, `uniformAndStorageBuffer16BitAccess` and `shaderInt8` are now enabled where the device supports them
- `WOWEE_VULKAN_VALIDATION=1` turns on the Khronos validation layer in a release build and routes its output to the log - the tool that identified the FSR3 failure above as SDK-side invalid shaders (4KB push constants against a 256-byte limit, NV-only SPIR-V extensions, descriptor mismatches)
- **Steam tonks stopped glowing.** The "steam" substring in the VFX classifier also matches SteamTonk vehicle models. Gating on low-poly geometry wasn't enough - the TBC/Turtle tonk overlay models are small enough to slip under the vertex threshold, so a tonk with a smoke emitter was classified as an additive spell effect and rendered translucent. Any "tonk"/"tank" token is now excluded outright; real steam effects never carry one. Covered by a classifier regression test
- **Cloaks are textured in the world, not just in the paperdoll.** The in-world player model read the cloak texture from ItemDisplayInfo's LeftModelTexture only, but some cloaks - Jaina's Radiance among them - store it in the right field, leaving them blank in the world while the character preview (which already checked both) looked right

### Bank & Guild Bank
- **Depositing at the bank uses your purchased bank bags.** The old path scanned only the main bank slots and announced "Bank is full" once they filled, ignoring bag space entirely; deposits now go through `CMSG_AUTOBANK_ITEM` so the server places the item in any free bank slot
- **Right-clicking a bank item withdraws it.** The bank slot renderer had drag and shift-link but no right-click handler at all, so right-clicks were silently dropped. Withdrawal now uses `CMSG_AUTOSTORE_BANK_ITEM`, letting the server place the item in any free bag rather than only the backpack
- **Guild vaults open when you interact with them.** Nothing called `openGuildBank()` for a type-34 GameObject, and `openGuildBank()` never sent `CMSG_GUILD_BANKER_ACTIVATE` - it only queried a tab, so no bank list ever arrived
- **Guild bank item transfers were malformed on the wire and silently dropped.** `CMSG_GUILD_BANK_SWAP_ITEMS` was missing the toChar direction byte, wrote splitedAmount as a mid-packet u8 rather than a trailing u32, and set bankToBank=1 on deposits, which sent the server down its bank-to-bank path. Both builders now match the 3.3.5a layout, with withdrawals using the autoStore sub-format so the server auto-places into a free inventory slot
- Right-clicking a bag item while the guild bank is open deposits it into the first free slot of the viewed tab, and bags open automatically with the vault so items are reachable. Clicking a tab previously sent a query without updating the active tab, so withdraw and deposit always targeted tab 0 - the active tab now syncs from each `SMSG_GUILD_BANK_LIST`
- The guild bank renders a full 98-slot (14×7) grid and looks items up by slot ID. It previously drew only the slots the server sent, which is a sparse list - often just the occupied ones, and nothing at all for an empty tab
- The bank's "Combine bags" toggle persists across relaunches (`bank_combine_bags` in settings.cfg); it was a function-local static that reset to the split view every session

### Crafting
- **Crafting while mounted no longer freezes the window.** `startCraftQueue` filled the queue and then called `castSpell`, which bails early when mounted - leaving the queue populated with nothing in flight and the UI stuck on "Crafting… N remaining" until you manually mounted and dismounted. It now dismounts synchronously before queueing, matching retail
- The recipe list is a draggable splitter and grows with the window. It was a fixed 260px while the detail pane absorbed all extra width, so enlarging the window never revealed a truncated recipe name; anything still too wide for the pane gets a hover tooltip with the full name

### Quests
- **Collect-item objectives advance as you loot.** 3.3.5a servers don't push collect counts the way they push kill credit, so a tracker relying on `SMSG_QUESTUPDATE_ADD_ITEM` alone never moved. Item objectives are now reconciled against actual bag contents on every inventory rebuild
- Newly accepted quests are tracked automatically, from both questgivers and shared-quest accepts. Login and resync loads are untouched, so the "show all when none tracked" fallback still covers quests you already had

### Character
- **Casting while mounted dismounts and then casts.** Previously any spell pressed while mounted just dismounted and dropped the cast. Airborne on a flying mount, the cast is refused with "You can't do that while flying" rather than dropping you out of the sky

### GM Tools
- **A searchable GM command browser**, on a new "GM" micro-menu button, over the existing 195-entry command reference. The left pane groups commands by first token (flattening to a filtered list while searching) with a max-permission filter; the right pane shows syntax, description and a security badge. Commands dispatch as SAY chat with the AzerothCore "." prefix, so the server still enforces the real permission level
- Command syntax is parsed into labeled form fields rather than a raw editable string - `#x` becomes a numeric input, `$x` a text input, `a/b` a dropdown, `[word]` an optional checkbox - with a live "Will send" preview, player/name fields defaulting to your current target, and an "Edit manually" escape hatch. Adds 12 more commonly-used commands (the reset family, repairitems, additemset, modify arenapoints/drunk/faction/xp/phase)
- **"Max Out Character"** detects your class and active expansion and queues a full setup: max level for the expansion (60/70/80), all class spells and talents, maxed skills, optionally 1000g, and a class-appropriate gear kit anchored on class legendaries. Commands drain one per frame to stay under the server's chat-flood protection, and per-slot toggles let you apply only the parts you want
- **`.gm fly on` actually lets you take off.** It sets the CAN_FLY movement flag, but flight physics were gated on `isPlayerFlying()`, which also wants FLYING - a flag the server only sets once you're already airborne. Flight is now driven from CAN_FLY, and the descend key (X) works on foot instead of only on a flying mount

## [v2.0.29-preview] - 2026-07-23

### World
- **Hairline seams between terrain tiles are gone.** Each tile's edge vertices were built by subtracting the chunk and per-vertex steps from the tile corner, so a tile's far edge (`…×TILE − TILE`) and its neighbour's near edge (`(…−1)×TILE`) - mathematically the same point - rounded to slightly different float32 values. The sub-yard gap opened T-junction cracks that showed as thin lines, worst far from the map origin (across Kalimdor). Vertex XY is now a single multiply from the tile index, `TILE_SIZE × (32 − tile − step/128)`, so the shared edge is bit-identical on both sides and the tiles meet exactly - no mesh-overlap or scale hacks
- **Game objects went missing after leaving an area and coming back, for the rest of the session.** Walking away dropped every instance of a mailbox or chest model, and the 60-second unused-model reaper then evicted the model itself; the reload on return did not reliably produce a drawn object. Game object models are now pinned in the renderer, so the reap/reload cycle never happens for them. They are a small bounded set - one per display ID actually encountered - and ambient doodads are still reaped normally
- Game objects are exempt from the adaptive doodad render distance. That distance collapses to its densest-scene value in any populated area, which in a city means roughly 200 units, so mailboxes and chests vanished well inside the range the server still considered them visible. They now hold a 600-unit floor; frustum and occlusion culling are unaffected
- GPU cull results are matched back to instances by ID rather than array index. The visibility buffer is read a full frame-slot cycle after it is written, and instances are appended and swap-removed in between, so a respawned object landing at the volatile tail of the array could inherit the verdict of whatever transient object held that slot two frames earlier
- Game objects no longer take the HiZ occlusion test at all. A mailbox or chest sits flush against a wall or doorframe, exactly where the coarse depth pyramid reports a false occlusion; once culled it stops being drawn, so it never regains the last-frame depth that would clear the false verdict, and it stayed invisible in place until the camera moved. These small gameplay props now opt out of occlusion culling entirely (frustum and distance culling still bound them), so they cannot vanish while in view

### Lighting
- **Hearth fires, campfires and forges cast light.** Fires express their flame as particle emitters rather than a glow card, and the path that turns emitters into a light was gated on lantern-like models - so a fireplace full of burning wood lit nothing at all. Open flame now takes that path, with a wider, warmer light than a candle wick, and forges are classified as the contained fires they are
- **Forges rendered as black windows.** `BLACKSMITHFORGE.m2` is nothing but the fire in the hearth, an effect card on a black background, but the additive override that handles exactly that shape was gated on spell effects, so it drew opaque and filled the opening with a black rectangle. Its black backing is colour-keyed too: the texture is `ARMORREFLECT`, whose name carries none of the flame or glow tokens the colour-key hint looks for
- Lamps, torches and braziers gutter. Each fixture's phase is hashed from its own placement, so no two pulse together - a synchronised row of street lamps reads as a rendering artifact rather than firelight - and the guttering drives the light each one casts, not just its glow sprite, since the pool of light on the ground is what the eye actually reads as fire
- Darkshire's town hall clock face is lit by a fire behind it. WMO emissive was a flag tuned for Stormwind's lamp glass, far too bright for a clock face, and is now a level: the new one keeps normal daylight shading, adds a warm glow that fades up as the scene darkens, and wavers on three detuned sines so the flame never visibly loops. A tight sun highlight and a Fresnel sheen sell the pane of glass over the dial
- Hearth fire light no longer turns the surrounding brickwork orange. Local lights are unshadowed, so their radius is how far the glow reaches straight through whatever surrounds the fire; at 11 units a hearth lit its entire chimney from the inside out

### UI
- **Target-gated abilities (Execute, Hammer of Wrath, ...) grey out until the target qualifies, and fail with a useful reason.** These read Spell.dbc's TargetAuraState - e.g. "target below 20% health" - which the client never consulted, so the button looked castable and the failure just said "Target aurastate". The action button now dims (with a tooltip naming the requirement) while the target isn't in the needed state, and the cast-failed message reads "Target must be below 20% health." and the like
- **The reputation panel gained real tracking controls.** Right-clicking a faction now offers, alongside "Track on Rep Bar", an **At War** toggle (declares war / makes peace via CMSG_SET_FACTION_ATWAR, disabled on peace-forced factions) and an **Inactive** toggle (parks it via CMSG_SET_FACTION_INACTIVE). Inactive factions are hidden behind a "Show inactive" checkbox - which reports how many are parked - and render dimmed when shown
- **"Your auction of … has sold!" named the wrong item ("Item #0").** The owner-notification packet was parsed with a phantom `action` field, which pushed the item-entry read to an offset holding a zero padding word; the real `item_template` sits at offset 20. It now parses correctly (and always reads as "sold", since expiry and outbids arrive on their own opcodes)
- **Readable letter/note items resolve their `$`-tokens.** The item-text window drew the body raw, so a quest letter showed literal markup like "$g himself : herself;". It now runs the same placeholder replacer as quest and chat text, filling in gender ($g), player name ($n), line breaks ($b), and the rest
- **The achievements window shows each achievement's real icon** instead of a gold star. Achievement.dbc's IconID (added to the DBC layout) resolves through SpellIcon.dbc to the artwork, rendered as a bordered 32px icon with the name and point value beside it; a star placeholder still fills the slot while an icon streams in or if it's missing
- **Raid target markers never appeared on marked enemies.** Three separate faults stacked: `GameHandler` kept its own copy of the marks that nothing ever wrote, so the target frame, nameplates, minimap and party list all read zeros; the wire format was inverted, with the full list (which carries only the icons that are set, not a fixed eight) and the single-mark form (which leads with the setter's GUID on WotLK but not on classic or TBC) swapped; and the marks were drawn as text symbols the font has no code points for, so they rendered as '?' boxes. Marks now use Blizzard's icon artwork, floating above the unit as in the original client, and are covered by tests across both wire layouts
- Solo players can set target markers. The server only broadcasts them to a group, so marking while ungrouped did nothing and the feature could not be used, or tested, without a second player. Grouped marking stays server-authoritative
- The DPS meter sits under the target frame instead of near the bottom of the screen, and can be dragged; the position persists, and right-click returns it home
- **The bank window lists the cost of each unpurchased bag slot.** The "Buy Slot" button gave no price and let you click slots out of order; it now shows the gold cost per slot from `BankBagSlotPrices.dbc`, and only the next slot in sequence is buyable - later ones are locked with their price shown. Buying now goes through an "are you sure?" confirmation that names the cost, rather than spending gold on a single click
- The bank has a Sort button that arranges the main bank and every bank bag by quality, then item ID, then stack size - the same ordering as the backpack Sort, driven client-side one swap per frame
- The bank can show every slot as one continuous grid via a "Combine bags" toggle, instead of splitting each bank bag into its own labeled section
- **Spell descriptions resolve their `$`-tokens everywhere, not just in the talent panel.** Buff/aura tooltips, the spellbook, and item "Use/Equip" effect lines showed raw markup like "Stamina and Spirit increased by $s1" or "Restores $/5;s1 health per second". Token substitution now lives on a shared `GameHandler::formatSpellDescription` used by all of them, and additionally handles the `$/N;` division token (food regen) alongside the base-point, duration, cross-spell, and plural/gender forms
- **Spell tooltips now show the full effect Description instead of the terse one-liner.** The client read Spell.dbc's short `Tooltip` string, so a food item said only "Restores 3 health per second" and never mentioned the Well Fed buff it grants. Descriptions now come from the `Description` column (falling back to `Tooltip`), so food reads "Restores 17 health over 18 sec … become well fed and gain 2 Stamina and Spirit for 15 min."
- **Talent tooltips describe what the talent actually does.** The talent panel read Spell.dbc's `Tooltip` column, whose index in the layouts pointed at an empty locale slot, so hovering a talent showed only its name and rank. Tooltips now pull the spell `Description` (added to every expansion's DBC layout at its verified column) and resolve WoW's `$`-token grammar against live spell data - `$s/$o/$m/$M` base points and `$d` durations, including cross-spell `$<spellId>` references like `$14201d`, plus `$l`/`$g` plural and gender forms - so "receive a $14201s1% damage bonus for $14201d" reads "receive a 4% damage bonus for 12 sec". Tokens with no local source (`$h` proc chance, `$t` period) are stripped cleanly rather than shown raw. An unlearned talent shows its rank-1 effect under "Effect:"
- **Spell.dbc `Tooltip` (and TBC `Rank`) columns pointed at the wrong offset.** The WotLK layout's `Tooltip` and the TBC layout's `Rank`/`Tooltip` indices assumed the wrong locale-block stride, landing on empty columns; they now point at the verified enUS strings, so spell rank text and short tooltips resolve on those clients too
- **The auction "Create Auction" item picker lists everything you can sell.** It only walked the 16-slot base backpack, so items in equipped bags never appeared; it now enumerates the backpack and every equipped bag, and posts the chosen item by its server GUID so any container works
- **New mail announces itself.** Receiving mail while online - or logging in with mail already waiting - now prints "You have new mail." to chat and plays a notification cue, on top of the existing minimap indicator; it fires once per unread state rather than repeating while the mail sits unread
- The keyring is interactive and always visible when enabled
- AddOns can be enabled and disabled from a manager on character select, and unimplemented addon widget methods fall back to no-ops rather than erroring
- The target frame no longer stays stuck at a previous target's width

### Quests
- Quest giver markers refresh as soon as an objective completes, rather than only after leaving and re-entering the area. Sweeps are coalesced behind a one-second cooldown, since one request fans out to a packet per nearby giver and completion events arrive in bursts
- Key-locked chests open by using the key item on them; unlocked and quest-gated chests open instead of being refused

### Audio
- Capital City Bells volume is independent of the ambient slider

### Character
- Barber shop appearance changes apply without a restart

---

## [v2.0.7-preview] - 2026-07-12

### Camera
- **Hills no longer clip through the third-person camera.** Terrain was only ever a floor clamp at the camera's final position, so a rise *between* the character and the camera sliced straight through the view and the clamp just popped the camera upward after the fact. The camera ray now marches the terrain heightfield (coarse ~1.25-unit steps, then bisection for a tight limit) and the resulting distance feeds the same asymmetric pull-in/recover smoothing as the WMO wall raycast. Worst case is ~28 bilinear height lookups a frame - negligible. Pull-in snaps 1:1 while the mouse or turn keys are actively rotating, since the 60 ms ease was exactly the window where a fast swing into a hillside still dipped underground
- The terrain march is skipped inside interior WMOs (terrain above a tunnel is not a real occluder) and when the pivot itself sits below the heightfield (caves, WMO basements, ADT holes), so it cannot pin the camera to first-person where the heightfield is irrelevant
- X now dives while swimming instead of toggling sit, water-exit assists are suppressed while diving, and the swim-depth gate only applies on water entry - deliberate dives can go arbitrarily deep

### UI
- Crafting panel reagent lines show live have/need counts, recounted every frame so consumption is visible mid-craft; Create/Create All disable when any reagent is short

---

## [v2.0.6-preview] - 2026-07-12

### Networking
- **Stop dropping every packet that has no payload.** `handlePacket()` ignored any packet whose body was empty, but `getSize()` is the payload length and the opcode is carried separately - for the many opcodes with no payload, the opcode *is* the message. All of them were swallowed before dispatch, which is also why no "unhandled opcode" warning ever fired for them. Eight registered opcodes were affected:
  - `SMSG_LOGOUT_COMPLETE` - the server logged the character out and moved on while the client waited forever, so the logout countdown ended and nothing happened
  - `SMSG_LOGOUT_CANCEL_ACK` - a cancelled logout was never confirmed
  - `SMSG_ATTACKSWING_NOTINRANGE` / `_BADFACING` / `_DEADTARGET` / `_CANT_ATTACK` - none of the four auto-attack errors ever reached the player
  - `SMSG_PET_BROKEN`, `SMSG_INVALIDATE_PLAYER`

### Logout
- `/quit` and `/exit` now leave the game when the server confirms the logout; `/logout` and `/camp` return to character select. They were all aliases of one command that did neither
- `/logout` was not a command at all: `aliases()` is the complete name list and it only listed camp, quit and exit, so `/help` had been advertising a command that silently did nothing
- The logout pose is a sit again. The server stuns the player to root them for the countdown, and we mapped `UNIT_FLAG_STUNNED` straight to the stun animation, which played over the sit and left the character slumped

### UI
- The breath, fatigue and feign-death bars count down. `SMSG_START_MIRROR_TIMER` hands the client a remaining time and a scale and the server then only re-syncs on change, but nothing ticked the value - so the breath bar sat frozen while you drowned. The sub-millisecond remainder is carried, so the timer does not run slow at high frame rates
- Fix the tail of `SMSG_START_MIRROR_TIMER`: it is paused(1) + spellId(4), not the reverse

---

## [v2.0.5-preview] - 2026-07-12

### Build
- **The build was shipping shaders compiled on 4 April.** `compile_shaders()` wrote its SPIR-V into the runtime tree, and the POST_BUILD step then copied the whole source `assets/` directory over it - including the `.spv` files tracked in git. The stale committed shaders won every build, so three months of GLSL edits never reached the GPU. Seven shaders were affected: `character.frag`, `character.vert`, `terrain.frag`, `water.frag`, `m2_particle.frag`, and both FSR2 compute shaders. Shaders now compile in place next to the GLSL, so the tracked `.spv` and the shader the GPU runs cannot diverge

### Character Select
- Preview is larger (panel widened, render target raised to 640x800), shows the character's equipped weapons, and stands them in their racial glue scene - Stormwind for humans, Durotar for orcs, and so on
- Scene backdrops are placed from the camera and attachment point the M2 carries (M2Loader now parses cameras); their geometry sits hundreds of units from the model origin, so nothing else can position them
- Weapons and enchant visuals no longer leak between characters: weapon attachment ran past an early return for characters whose body skin could not be composited, and fixed model ids meant every character after the first was handed the first one's weapon model

### Rendering
- Backdrops are no longer erased by the character alpha heuristics. Stormwind's walls are DXT5 with an unused alpha channel (mean alpha 17/255, every texel below the cutoff), and inferring a cutout from "the texture has alpha" discarded the whole building, leaving the sky showing through it

### Item Enhancements
- Temporary weapon enchants show as the weapon's icon with its remaining time, in the right slot. SMSG_ITEM_ENCHANT_TIME_UPDATE carries the item's *enchantment* slot (TEMP_ENCHANTMENT_SLOT = 1), not the equipment slot, so every temporary enchant was labelled "Off Hand" - even on a two-hander

### Merged
- Extract `buildFactionHostilityMap()` into a shared free function (#95)

---

## [v2.0.4-preview] - 2026-07-12

### UI
- Show the build version and date bottom-left on the login screen and right-aligned in the settings window
- `core/version.hpp` is generated from `git describe --tags --abbrev=0` by `cmake/GitVersion.cmake`, so the client always reports the last tagged release. It regenerates on every build rather than only when cmake reconfigures, and rewrites the header only when the version actually changed
- The build stamp is a date, not a timestamp: a clock time would change the header every build and force a full recompile of everything including it

### Build
- Un-ignore `cmake/*.cmake`. The repo's blanket `*.cmake` rule targets CMake build output and would have silently excluded the new hand-written module from the tree, breaking a fresh clone

---

## [v2.0.3-preview] - 2026-07-12

### Item Enhancements (sharpening stones, weightstones, weapon oils)
- Send TARGET_FLAG_ITEM in CMSG_USE_ITEM. Item-enhancement consumables cast their spell onto another item, but the client only ever wrote a unit or self target, so the server dropped the cast and the item did nothing
- Using such an item now reads the on-use spell's Spell.dbc Targets mask and arms an item-targeting cursor; the next item clicked (in bags or equipped) receives the enchant. Escape or right-click cancels
- Add the Spell.dbc `Targets` column to all four expansion layouts (Classic 13, TBC 14, WotLK 16)
- Weapon enchant visuals: resolve SpellItemEnchantment → ItemVisuals → ItemVisualEffects and attach the effect M2 (e.g. the sharpening-stone glint) to the weapon model's item-visual attachment points, rendered additive and unlit
- Applying an enchant now marks equipment dirty even though the displayInfoId is unchanged, so the visual appears without re-equipping

### Bug Fixes
- Read enchant names from the correct SpellItemEnchantment.dbc column. The name moved across expansions (Vanilla 10, TBC 13, WotLK 14) but every caller used field 8, an integer column that getString() treated as a string-block offset - so names came back garbled mid-string ("Sharpened (+2 Damage)" surfaced as "ockbiter 3"). Resolved from the record width via `detectEnchantmentNameField()`

### Tests
- New `test_use_item_packet` suite: CMSG_USE_ITEM SpellCastTargets encoding for WotLK, Classic and TBC (item, unit, and self targeting)
- DBC tests for enchant name/ItemVisual column detection and the enchant → effect-model resolution chain

---

## [v1.9.7-preview] - 2026-07-09

### Bug Fixes
- Fix world login pipeline: login-critical opcodes (AUTH_CHALLENGE, AUTH_RESPONSE, CHAR_ENUM, CHAR_CREATE, CHAR_DELETE, WARDEN_DATA) now fall back to hardcoded wire values when opcode table lookup fails, preventing "Unhandled world opcode: 0x1ec" blocking character list retrieval (issue #87)
- OpcodeTable::loadFromJson() now loads into temporaries and only swaps on success - a failed reload no longer wipes the working table
- Integrity hash is now build-aware: Classic-era DLLs (fmod.dll, ijl15.dll, dbghelp.dll, unicows.dll) only required for builds <=6005 or Turtle; TBC/WotLK clients hash only the .exe

### Animation & Camera
- Rework strafing to use walk/run animations with SpineLow bone torso twist instead of dedicated strafe/run-left/right animations
- Add `setInstanceTorsoYaw()` to CharacterRenderer for per-instance upper-body rotation
- Camera smoothing snaps 1:1 while actively dragging or keyboard turning instead of always lerping, reducing perceived input lag
- Add `travelYaw_` tracker to CameraController for movement vector heading separate from camera facing
- Mount strafing uses MOUNT_RUN_LEFT/RIGHT animations when available
- Default mouse invert changed to off

### Tests
- Add "OpcodeTable failed reload preserves existing data" test case

---

## [v1.9.1-preview] - released, captures changes since v1.8.9-preview

### Architecture
- Break Application::getInstance() singleton from GameHandler via GameServices struct
- EntityController refactoring (SOLID decomposition)
- Extract 8 domain handler classes from GameHandler
- Replace 3,300-line switch with dispatch table
- Multi-platform Docker build system (Linux, macOS arm64/x86_64, Windows cross-compilation)
- Decompose ChatPanel monolith into 15+ modules under `src/ui/chat/` with IChatCommand interface, ChatCommandRegistry, MacroEvaluator, ChatMarkupParser/Renderer, ChatBubbleManager, ChatTabManager, GameStateAdapter, and 11 command modules (PR #62)
- Decompose WorldMap (1,360 LOC) into 16 modules under `src/rendering/world_map/` with WorldMapFacade (PIMPL), CompositeRenderer, DataRepository, CoordinateProjection, ViewStateMachine, 9 overlay layers (PR #61)
- Extract reusable CatmullRomSpline module to `src/math/` with O(log n) binary search and fused position+tangent evaluation (PR #60)
- Decompose TransportManager (`transport_manager.cpp` 1,200→~370 LOC): extract TransportPathRepository, TransportClockSync, TransportAnimator; consolidate 7 duplicated spline parsers into `spline_packet.cpp` (PR #60)

### World Editor (tools/editor/)
- Standalone world editor for creating custom WoW zones (~130k LOC across ~500 source files in `tools/editor/`, including procedural mesh/texture generators)
- 6 editing modes: Sculpt, Paint, Objects, Water, NPCs, Quests
- 30+ terrain tools: procedural generators (hill, mesa, crater, canyon, island, ridge, dunes), thermal erosion, noise, mirror/rotate, stamp copy/paste with file persistence
- Multi-select objects (Ctrl+Shift+Click), Select All (Ctrl+A), Select by Type (M2/WMO)
- Time-of-day lighting with dawn/dusk/night transitions and color pickers
- Texture eyedropper (Alt+Click), brush size presets + bracket keys
- Object tools: snap to ground, align to slope, flatten terrain around buildings, scatter with auto-align
- River/road path tool with click-to-set points and translucent preview ribbon
- Quest chains with circular reference detection, inline editing, load/save
- 631 creature presets across 8 categories with patrol path editing
- Full undo/redo for ALL terrain operations (generators, transforms, paint)
- Auto-save with configurable interval, unsaved changes quit confirmation
- Zone rename, recent zones menu, adjacent tile export with edge stitching
- Zone metadata panel: configurable Map ID, Display Name, Description
- Zone gameplay flags: Allow Flying, PvP, Indoor, Sanctuary (serialized to zone.json)
- Zone audio configuration: music track, day/night ambience, volume sliders, presets
- PNG/JPG/BMP/TGA heightmap image import (any resolution, 8/16-bit, undoable)
- Collision slope overlay on minimap (steep terrain visualization)
- Client-side WOC collision loading with walkability queries
- Zone map image export: colored top-down PNG with terrain, water, objects
- SQL spawn export for AzerothCore/TrinityCore (creature_template, creature,
  waypoint_data, quest_template - ready-to-import .sql files)
- Server module generator: one-click AzerothCore module with map registration,
  spawns, teleport command, zone flags, conf snippet, and admin README
- Biome vegetation auto-population: one-click procedural placement of
  trees, rocks, bushes, ferns per biome (10 biomes with density rules)
- Live open format validation (0-7 score) in File menu

### Novel Open Formats (7/7 Blizzard format replacements)
- ADT → WOT/WHM: terrain metadata + binary heightmap with alpha maps and doodad/WMO placements
- WDT → zone.json: map definition with full placement arrays
- BLP → PNG: texture override system
- DBC → JSON: data tables via DBCFile::loadJSON()
- M2 → WOM (WOM1/WOM2): static models + animated models with bones, keyframes, skeletal binding
- WMO → WOB (WOB1): buildings with material flags/shader/blendMode, doodad rotation
- Collision → WOC (WOC1): walkability mesh with slope classification, hole support, water flags
- WCP (WCP1): content pack archive with categorized file list
- Terrain stamps: portable terrain features saved as JSON
- All formats documented in FORMAT_SPEC.md v1.1
- Client auto-loads open formats from custom_zones/ and output/ directories
- Batch convert: M2→WOM and WMO→WOB from filesystem or asset manifest
- WCP Import & Load: one-click unpack + auto-open for editing
- 328 test assertions across 84 test cases (DBC binary+JSON, WOB, WHM, WOT, WOC)

### Features
- Spell visual effects system with bone-tracked ribbons and particles (PR #58)
- GM command support: 190-command data table with dot-prefix interception, tab-completion, `/gmhelp` with category filter (PR #62)
- ZMP pixel-accurate zone hover detection on world map (PR #63)
- Textured player arrow (MinimapArrow.blp) on world map (PR #63)
- Multi-segment path interpolation for entity movement (PR #59)
- Character screen keyboard navigation (Up/Down/Enter) (PR #59)

### Bug Fixes (v1.8.10+)
- Fix walk/run animation persisting after entity arrival (PR #59)
- Fix entity teleport during dead-reckoning overrun phase (PR #59)
- Fix Vulkan crash on window resize when minimized (0×0 extent) (PR #59)
- Fix quest log not populating on quest accept (PR #59)
- Fix hit-reaction animation being overridden on next frame (PR #59)
- Fix ChatType enum values to match WoW wire protocol (SAY=0x01 not 0x00) (PR #62)
- Fix BG_SYSTEM_* values from 82–84 (UB in bitmask shifts) to 0x24–0x26 (PR #62)
- Fix infinite Enter key loop after teleport (PR #62)
- Remove stale kVOffset (-0.15) from zone hover detection causing ~15% vertical offset
- Add null guard for cachedGameHandler_ in ChatPanel input callback
- Fix cosmic highlight aspect ratio with resolution-independent square rendering
- Skip transport waypoints with broken coordinate conversion instead of silent use
- Fix spline endpoint validation bypass for entities near world origin
- Fix off-by-one in chat link insertion buffer capacity check
- Zero window border in world map to eliminate content/window gap

### Tests
- Add 19 new test files (27 total, up from 8):
  - Chat: chat_markup_parser, chat_tab_completer, gm_commands, macro_evaluator
  - World map: world_map, coordinate_projection, exploration_state, map_resolver, view_state_machine, zone_metadata
  - Transport/spline: spline, transport_components, transport_path_repo
  - Animation: animation_ids, locomotion_fsm, combat_fsm, activity_fsm, anim_capability, indoor_shadows

### Bug Fixes (v1.8.2–v1.8.9)
- Fix VkTexture ownsSampler_ flag after move/destroy (prevented double-free)
- Fix unsigned underflow in Warden PE section loading (buffer overflow on malformed modules)
- Add bounds checks to Warden readLE32/readLE16 (out-of-bounds on untrusted PE data)
- Fix undefined behavior: SDL_BUTTON(0) computed 1 << -1 (negative shift)
- Fix BigNum::toHex/toDecimal null dereference on OpenSSL allocation failure
- Remove duplicate zone weather entry silently overwriting Dustwallow Marsh
- Fix LLVM apt repo codename (jammy→noble) in macOS Docker build
- Add missing mkdir in Linux Docker build script
- Clamp player percentage stats (block/dodge/parry/crit) to prevent NaN from corrupted packets
- Guard fsPath underflow in tryLoadPngOverride

### Code Quality (v1.8.2–v1.8.9)
- 30+ named constants replacing magic numbers across game, rendering, and pipeline code
- 55+ why-comments documenting WoW protocol quirks, format specifics, and design rationale
- 8 DRY extractions (findOnUseSpellId, createFallbackTextures, finalizeSampler,
  renderClassRestriction/renderRaceRestriction, and more)
- Scope macOS -undefined dynamic_lookup linker flag to wowee target only
- Replace goto patterns with structured control flow (do/while(false), lambdas)
- Zero out GameServices in Application::shutdown to prevent dangling pointers

---

## [v1.8.1-preview] - 2026-03-23

### Performance
- Eliminate ~70 unnecessary sqrt ops per frame; constexpr reciprocals and cache optimizations
- Skip bone animation for LOD3 models; frustum-cull water surfaces
- Eliminate per-frame heap allocations in M2 renderer
- Convert entity/skill/DBC/warden maps to unordered_map; fix 3x contacts scan
- Eliminate double map lookups and dynamic_cast in render loops
- Use second GPU queue for parallel texture/buffer uploads
- Time-budget tile finalization to prevent 1+ second main-loop stalls
- Add Vulkan pipeline cache persistence for faster startup

### Bug Fixes
- Fix spline parsing with expansion context; preload DBC caches at world entry
- Fix NPC/player attack animation to use weapon-appropriate anim ID
- Fix equipment visibility and follow-target run speed
- Fix inspect (packed GUID) and client-side auto-walk for follow
- Fix mail money uint64, other-player cape textures, zone toast dedup, TCP_NODELAY
- Guard spline point loop against unsigned underflow; guard hexDecode/stoi/stof
- Fix infinite recursion in toLowerInPlace and operator precedence bugs
- Fix 3D audio coords for PLAY_OBJECT_SOUND; correct melee swing sound paths
- Prevent Vulkan sampler exhaustion crash; skip pipeline cache on NVIDIA
- Skip FSR3 frame gen on non-AMD GPUs to prevent driver crash
- Fix chest GO interaction (send GAMEOBJ_USE+LOOT together)
- Restore WMO wall collision threshold; fix off-screen bag positions
- Guard texture log dedup sets with mutex for thread safety
- Fix lua_pcall return check in ACTIONBAR_PAGE_CHANGED

### Features
- Render equipment on other players (helmets, weapons, belts, wrists, shoulders)
- Target frame right-click context menu
- Crafting sounds and Create All button
- Server-synced bag sort
- Log GPU vendor/name at init

### Security
- Add path traversal rejection and packet length validation

### Code Quality
- Packet API: add readPackedGuid, writePackedGuid, writeFloat, getRemainingSize,
  hasRemaining, hasData, skipAll (replacing 1300+ verbose expressions)
- GameHandler helpers: isInWorld, isPreWotlk, guidToUnitId, lookupName,
  getUnitByGuid, fireAddonEvent, withSoundManager
- Dispatch table: registerHandler, registerSkipHandler, registerWorldHandler,
  registerErrorHandler (replacing 120+ lambda wrappers)
- Shared ui_colors.hpp with named constants replacing 200+ inline color literals
- Promote 50+ static const arrays to constexpr across audio/core/rendering/UI
- Deduplicate class name/color functions, enchantment cache, item-set DBC keys
- Extract settings tabs, GameHandler::update() phases, loadWeaponM2 into methods
- Remove 12 duplicate dispatch registrations and C-style casts
- Extract toHexString, toLowerInPlace, duration formatting, Lua return helpers
