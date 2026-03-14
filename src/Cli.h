#include <Arduino.h>
#ifndef _H_cli_
#define _H_cli_

class Cli {
public:
    static const int MAX_ARGC = 8;

private:
    char buffer[128];
    char *bufptr;
    const char *prompt;
    bool printPrompt;

public:
    const char *argv[MAX_ARGC+1]; // max 8 arguments (including command itself)
    int argc;

public:

    Cli(const char *_prompt = 0) : prompt(_prompt ? _prompt : ">"), bufptr(buffer) { buffer[0] = '\0'; printPrompt = true; }
    // returns true on 'enter'.  getBuffer() to get string
    void setup(const char *_prompt);
    bool loop(Stream &serial);

    const char *getBuffer() const { return buffer; }   
    String getString() const { return String(buffer); }
    const char *parseArguments();   // returns argv[0].  sets argv and argc.  Modifies the input buffer by inserting null terminators
};

#endif // _H_cli_