#include <Arduino.h>
#include "Loopable.h"

bool Loopable::firstLoop = true;
// Static member definitions
Loopable* Loopable::head = nullptr;
Loopable* Loopable::tail = nullptr;

void Loopable::insert_sorted()
{
    if (!head) {
        head = tail = this;
        return;
    }

    Loopable* current = head;

    // Find first element with greater priority
    while (current && current->priority <= priority)
    {
        current = current->next;
    }

    if (!current)
    {
        // Insert at end
        prev = tail;
        tail->next = this;
        tail = this;
    }
    else if (current == head)
    {
        // Insert at beginning
        next = head;
        head->prev = this;
        head = this;
    }
    else
    {
        // Insert before current
        prev = current->prev;
        next = current;
        current->prev->next = this;
        current->prev = this;
    }
}

void Loopable::unlink()
{
    if (!prev && !next && head != this)
        return; // Not linked

    if (prev)
        prev->next = next;
    else
        head = next;

    if (next)
        next->prev = prev;
    else
        tail = prev;

    prev = nullptr;
    next = nullptr;
}

void 
Loopable::loopAll()
{
    if (Loopable::head == nullptr) {
        return;
    }
    Loopable *current = Loopable::head;
    do {
        if (firstLoop) {
            Serial.printf("Loopable: Looping %s (priority %d)\n", current->name ? current->name : "<unnamed>", current->priority);
        }
        current->loop();
        current = current->next;
    } while (current);

    if (firstLoop) {
        firstLoop = false;
    }   
}

Loopable::~Loopable()
{
    unlink();
}