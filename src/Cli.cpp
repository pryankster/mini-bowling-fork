#include "Cli.h"

void Cli::setup(const char *_prompt)
{
    prompt = _prompt;
}

bool Cli::loop(Stream &serial)
{
    if (printPrompt) {
        serial.print(prompt);
        printPrompt = false;
        buffer[0] = '\0';
        bufptr = buffer;
    }

    if (!serial.available())
        return false;

    char c = serial.read();
    if (c == '\n') { // || c == '\r') {
        printPrompt = true;
        serial.println();
        return true;
    } else if (c == '\b' || c == 127) { // handle backspace
        if (bufptr > buffer)
        {
            bufptr--;
            *bufptr = '\0';
            serial.print("\b \b"); // erase character from terminal
        }
    } else if (isPrintable(c) && (bufptr - buffer < sizeof(buffer) - 1)) {
        *bufptr++ = c;
        *bufptr = '\0';
        serial.print(c); // echo character back to terminal
    }
    return false;
}

// helper function to make argv-style argument parsing easier.  
// Modifies the input string by inserting null terminators, 
// so the caller should pass a copy of the original string if it needs to be preserved.
const char *Cli::parseArguments()
{
    argc = 0;
    char *token = strtok(buffer," ");
    while (token != nullptr && argc < MAX_ARGC) {
        // Serial.print("DEBUG: parsed argument: "); Serial.print(argc); Serial.print(": "); Serial.println(token);   
        argv[argc++] = token;
        token = strtok(nullptr, " ");
    }
    argv[argc] = nullptr; // null-terminate the argv array
    // Serial.print("DEBUG: total arguments parsed: "); Serial.println(argc);
    return argv[0] ? argv[0] : ""; // return command (argv[0]) or empty string if no command
}