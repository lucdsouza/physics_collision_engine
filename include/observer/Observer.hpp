#ifndef INCLUDE_OBSERVER_OBSERVER_H
#define INCLUDE_OBSERVER_OBSERVER_H

#include <functional>
#include <memory>
#include <unordered_map>
#include <string>
#include <vector>


/**
* @brief Implementation of the Observer Pattern.
*
* The Observer Pattern was implemented using templates in order to
* allow the usage of different types when notifying the listeners. It
* also uses weak pointers to avoid ownership of the listeners.
*/
template <typename T>
class Observer {
    public:
        using Callback = std::function<void(const T&)>;

/**
* @brief It subscribes a listener to an event.
*
* The listener is subscribed to an event using weak pointers so the
* Observer does not keep ownership over the listener. It is possible
* to subscribe any callable such as functions, methods, lambdas
* and/or methods (through lambdas).
*
* @param event The event to be subscribed to.
* @param callback The function that will be subscribed to the event.
* @return The shared pointer that holds the listener alive.
*/
        std::shared_ptr<Callback> subscribe(int event, Callback callback) {
            std::shared_ptr<Callback> shared = std::make_shared<Callback>(
                std::move(callback)
            );

            this->_observers[event].push_back(shared);

            return shared;
        }

/**
* @brief Notify an event to the listeners.
*
* This method calls each callback passing the data to them.
*
* @param event The event that will be notified.
* @param data The data to be served to the callbacks.
*/
        void notify(int event, const T& data) {
            typename CallbackVector::iterator
                it = this->_observers[event].begin();
            while(it != this->_observers[event].end()) {
                if (std::shared_ptr<Callback> sp = it->lock()) {
                    (*sp)(data);
                    ++it;

                } else {
                    it = this->_observers[event].erase(it);
                }
            }
        }

    private:
        using CallbackVector = std::vector<std::weak_ptr<Callback>>;
        using EventMap = std::unordered_map<int, CallbackVector>;
    
        EventMap _observers;
};

#endif
