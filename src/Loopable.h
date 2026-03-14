#ifndef _H_Loopable_
#define _H_Loopable_    

class Loopable {
private:
    static Loopable *head;
    static Loopable *tail;
    static const int NOT_LOOPABLE = -1; // if a Loopable has this priority, it won't be added to the loop list and won't be looped automatically.
    static bool firstLoop;
protected:
    const int priority;
    const char *name; // optional name for debugging
private:
    Loopable *next;
    Loopable *prev;
    void insert_sorted();
    void unlink();


public:
    // Non-copyable (important to avoid duplicate nodes)
    Loopable(const Loopable&) = delete;
    Loopable& operator=(const Loopable&) = delete;

    Loopable(const char *_name, int _priority = 0) : name(_name), priority(_priority), next(nullptr), prev(nullptr)
    {
        if (priority != NOT_LOOPABLE) {
            insert_sorted();
        }
    }

    virtual ~Loopable();

    virtual void loop() = 0;
    const char *getName() const { return name; }    

public:
    static void loopAll();
};

class LoopableProxy : public Loopable {
    void (*loopFunc)();
public:
    LoopableProxy(const char *_name, int _priority = 0, void(*loopFunc)() = nullptr) : Loopable(_name, _priority), loopFunc(loopFunc) {}

    void loop() override {
        if (loopFunc) {
            loopFunc();
        }
    }
};

#endif // _H_Loopable_