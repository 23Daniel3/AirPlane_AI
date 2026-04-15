#ifndef COMMAND_HPP
#define COMMAND_HPP

class Command {
public:
    virtual ~Command() {}

    // Ciclo de vida igual WPILib
    virtual void initialize() {}
    virtual void execute() = 0;
    virtual bool isFinished() { return false; }
    virtual void end(bool interrupted) {}
};

#endif