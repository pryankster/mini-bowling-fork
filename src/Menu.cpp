#include "Menu.h"

// --------------------------------------------------------------------------------------
// MenuItem impl.
// --------------------------------------------------------------------------------------

const Menu* Menu::currentMenu = NULL;
bool Menu::printMenu = false;
bool Menu::printPrompt = false;
const MenuItem* Menu::anyMenuItems = nullptr;

void
Menu::setNextMenu(Stream& out, const Menu* nextMenu)
{
    if (currentMenu && currentMenu->menuExit && currentMenu != nextMenu) {
        currentMenu->menuExit(out, currentMenu);
    }
    currentMenu = nextMenu;
    if (currentMenu && currentMenu->menuEnter && currentMenu != nextMenu) {
        currentMenu->menuEnter(out, currentMenu);
    }
    printMenu = true;
    printPrompt = true;
}

void
Menu::loop(Stream& serial)
{
    if (currentMenu == NULL) {
        serial.println(F("No current menu.  Fixme!"));
        while (true)
            ;
    }

    if (printMenu) {
        currentMenu->print(serial);
        printMenu = false;
    }
}

void 
Menu::handleHelpCommand(Stream &out, const MenuItem *const item, int argc, const char **argv) 
{
    Menu::printMenu = true;
    out.println();
}

bool
Menu::handleInput(Stream& serial, Cli &cli)
{
    if (! cli.loop(serial)) return false;

    auto argv0 = cli.parseArguments();

    if (argv0 == nullptr || strlen(argv0) == 0) {  
        return false;
    }

    if (strcasecmp(argv0, "h") == 0 || strcmp(argv0, "?") == 0 || strcasecmp(argv0, "help") == 0) {
        printMenu = true;
        return true;
    }
    if (currentMenu->dispatch(serial, cli.argc, cli.argv)) {
        return true;
    }
    serial.println(F("Invalid command.  Use 'h' or 'help' for help."));
    return false;
}

void
Menu::setAnyMenuItems(const MenuItem* const _items)
{
    anyMenuItems = _items;
}   


bool
Menu::dispatch(Stream& serial, int argc, const char **argv) const
{
    for (auto i = items; !i->isEOL(); i++) {
        if (i->match(serial, argc, argv))
            return true;
    }
    if (anyMenuItems != nullptr) {
        for (auto i = anyMenuItems; i != nullptr && !i->isEOL(); i++) {
            if (i->match(serial, argc, argv))
                return true;
        }
    }
    return false;
}

void
Menu::print(Stream& out) const
{
    // print header
    if (title) {
        out.print(F(" ========== "));
        out.print(title);
        out.println(F(" ========== "));
    }
    // compute max width of items
    int maxWidth = 10;
    for (const auto* i = items; !i->isEOL(); i++) {
        auto itemWidth = i->choiceWidth();
        if (itemWidth > maxWidth)
            maxWidth = itemWidth;
    }
    // format menu items
    for (const auto* i = items; !i->isEOL(); i++) {
        i->format(maxWidth, out);
    }
    out.println();
}

// --------------------------------------------------------------------------------------
// MenuItem impl.
// --------------------------------------------------------------------------------------

int
MenuItem::choiceWidth() const
{
    if (type == MSG)
        return 0;
    if (isEOL())
        return 0;
    int len = 0;
    if (shortcut) {
        len += strlen(shortcut) + 3; // account for " ()"
    }
    if (choice) {
        len += strlen(choice);
    }
    return len;
}

void
MenuItem::format(int choiceWidth, Stream& out) const
{
    switch (type) {
        case EOL:
            out.println();
            return;
        case MSG:
            out.print(descr ? descr : "");
            if (functionCall) {
                functionCall(out, this, 0, nullptr);
            }
            out.println();
            return;
        case GOTO_MENU:
        case FUNCTION_CALL:
            if (choice == nullptr || descr == nullptr)
                return;
            static char buf[128];
            if (shortcut)
                snprintf(buf, sizeof(buf) - 1, "%s (%s)", choice, shortcut);
            else
                snprintf(buf, sizeof(buf) - 1, "%s", choice, shortcut);
            out.printf("  %-*.*s - %s\n", choiceWidth, choiceWidth, buf, descr);
            break;
    }
}

bool
MenuItem::invoke(Stream& out, int argc, const char **argv) const
{
    switch (type) {
        case GOTO_MENU:
            if (gotoMenu == nullptr) {
                out.println(F("Invalid menu item: gotoMenu is null.  Fixme!"));
                return false;
            }
            Menu::setNextMenu(out, gotoMenu);
            return true;
            break;
        case FUNCTION_CALL:
            if (functionCall == nullptr) {
                out.println(
                  F("Invalid menu item: functionCall is null.  Fixme!"));
                return false;
            }
            functionCall(out, this, argc, argv);
            return true;
            break;
        case EOL:
            break;
        default:
            out.println(F("Invalid menu item type.  Fixme!"));
            while (true) {
                ;
            }
            break;
    }
    return false;
}

bool
MenuItem::match(Stream& out, int argc, const char **argv) const
{
    if ((choice && strcasecmp(argv[0], choice) == 0) || (shortcut && strcasecmp(argv[0], shortcut) == 0)) {
        return invoke(out, argc, argv);
    }
    return false;
}