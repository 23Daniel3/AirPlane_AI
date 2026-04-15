#ifndef COMMAND_SCHEDULER_HPP
#define COMMAND_SCHEDULER_HPP

#include <vector>
#include "SubsystemBase.hpp"
#include "Command.hpp"

class CommandScheduler {
private:
    std::vector<SubsystemBase*> subsystems;
    std::vector<Command*> activeCommands;

    CommandScheduler() {} // Singleton

public:
    static CommandScheduler& getInstance() {
        static CommandScheduler instance;
        return instance;
    }

    void registerSubsystem(SubsystemBase* sub) {
        subsystems.push_back(sub);
    }

    void schedule(Command* cmd) {
        cmd->initialize();
        activeCommands.push_back(cmd);
    }

    void run() {
        // 1. Roda o periodic de todos os sensores/atuadores
        for (auto sub : subsystems) {
            sub->periodic();
        }

        // 2. Roda os comandos
        for (auto it = activeCommands.begin(); it != activeCommands.end(); ) {
            (*it)->execute();
            if ((*it)->isFinished()) {
                (*it)->end(false);
                it = activeCommands.erase(it);
            } else {
                ++it;
            }
        }
    }
};

// Implementação do construtor da Base para auto-registro
inline SubsystemBase::SubsystemBase(std::string n) : name(n) {
    CommandScheduler::getInstance().registerSubsystem(this);
}

#endif