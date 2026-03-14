#include <Arduino.h> // for Stream

#ifndef _H_Menu_
#define _H_Menu_

#include <memory>
#include <vector>
#include "Cli.h"  

// forward declare
class Menu;
class MenuItem;

typedef void (*MenuItemFunction)(Stream&, const MenuItem* const, int argc, const char **argv);
typedef void (*MenuEnterExitFunction)(Stream&, const Menu*);

class MenuItem
{
  public:
    enum Type
    {
        EOL,
        MSG,
        GOTO_MENU,
        FUNCTION_CALL
    } type;

  private:
    const char* const choice;
    const char* const shortcut;
    const char* const descr;
    union
    {
        const Menu* gotoMenu;
        const MenuItemFunction functionCall;
    };

  public:
    bool isEOL() const { return type == EOL; }
    int choiceWidth() const;
    const char* getChoice() const { return choice ? choice : "<NULL>"; }
    void format(int choiceWidth, Stream& out) const;
    bool match(Stream& out, int argc, const char **argv) const;

    // MenuItem() - Empty menu item, used for end-of-list
    // MenuItem(descr) - A non-selectable message line (can be used for section headers or instructions
    // MenuItem(descr, function) - A non-selectable message line that also invokes a function (e.g. to print dynamic status)
    // MenuItem(function) - A non-selectable message line that invokes a function (e.g. to print dynamic status)
    // MenuItem(choice, shortcut, descr, gotoMenu) - A selectable menu item that goes to another menu
    // MenuItem(choice, shortcut, descr, function) - A selectable menu item that invokes a function when selected (e.g. to toggle something or perform an action)

    constexpr MenuItem(Type _type = EOL)
      : type(_type)
      , choice(nullptr)
      , shortcut(nullptr)
      , descr(nullptr)
      , gotoMenu(nullptr)
    {
    }

    constexpr MenuItem(const char* const _descr,
                       MenuItemFunction _functionCall = nullptr)
      : type(MSG)
      , choice(nullptr)
      , shortcut(nullptr)
      , descr(_descr)
      , functionCall(_functionCall)
    {
    }

    constexpr MenuItem(const char* const _choice,
                       const char* const _shortcut,
                       const char* const _descr,
                       const Menu& _gotoMenu)
      : type(GOTO_MENU)
      , choice(_choice)
      , shortcut(_shortcut)
      , descr(_descr)
      , gotoMenu(&_gotoMenu)
    {
    }

    constexpr MenuItem(const char* const _choice,
                       const char* const _shortcut,
                       const char* const _descr,
                       const MenuItemFunction _functionCall = nullptr)
      : type(FUNCTION_CALL)
      , choice(_choice)
      , shortcut(_shortcut)
      , descr(_descr)
      , functionCall(_functionCall)
    {
    }

    bool invoke(Stream& out, int argc, const char **argv) const;

    ~MenuItem() = default;
};

class Menu
{

  private:
    const char* title;
    const MenuItem* items;
    const MenuEnterExitFunction menuEnter;
    const MenuEnterExitFunction menuExit;

  public:
    constexpr Menu(const char* _title,
                   const MenuItem* const _items,
                   const MenuEnterExitFunction _menuEnter = nullptr,
                   const MenuEnterExitFunction _menuExit = nullptr)
      : title(_title)
      , items(_items)
      , menuEnter(_menuEnter)
      , menuExit(_menuExit)
    {
    }

    void print(Stream& out) const;
    bool dispatch(Stream& out, int argc, const char **argv) const;

  protected:
    static const Menu* currentMenu;
    static const MenuItem* anyMenuItems;
    static bool printMenu;
    static bool printPrompt;

  public:
    static void setNextMenu(Stream& out, const Menu* nextMenu);
    static void loop(Stream& out);
    static bool handleInput(Stream& out, Cli& cli);

    static void handleHelpCommand(Stream &out, const MenuItem *const item, int argc, const char **argv);
    static void setAnyMenuItems(const MenuItem* const _items); // set common menu items for all menus (e.g., back/help)

    static constexpr MenuItem EOL = MenuItem(MenuItem::Type::EOL);
    static constexpr MenuItem BLANK_LINE = MenuItem("");
};

#endif // _H_Menu_