#ifndef MISSIONPHASE_H
#define MISSIONPHASE_H

#include <array>
#include <optional>


// Ýòè ÷èñëà ñîõðàíÿþòñÿ â SQLite.
// Ôàçû ìèññèè
enum class MissionPhase {
    
    Reserved = 0,                       // ÇÀÐÅÇÅÐÂÈÐÎÂÀÍÎ
    ToRestaurant = 1,                   // ÄÂÈÆÅÍÈÅ Â ÐÅÑÒÎÐÀÍ
    AtRestaurant = 2,                   // Â ÐÅÑÒÎÐÀÍÅ
    ToCustomer = 3,                     // Ê ÊËÈÅÍÒÓ
    ToBase = 4,                         // ÍÀ ÁÀÇÓ
    Completed = 5                       // ÂÛÏÎËÍÅÍÎ


};

// Ñîáûòèÿ ìèññèè
enum class MissionEvent {

    Start,                              // ÑÒÀÐÒ
    ArriveAtRestaurant,                 // ÏÐÈÁÛË Â ÐÅÑÒÎÐÀÍ
    PickUpOrder,                        // ÇÀÁÐÀË ÇÀÊÀÇ
    DeliverOrder,                       // ÄÎÑÒÀÂÈË ÇÀÊÀÇ
    ArriveAtBase                        // ÏÐÈÁÛË ÍÀ ÁÀÇÓ

    };


// Îïðåäåëÿåò ôàçû ìèññèè, ñîáûòèÿ è òàáëèöó äîïóñòèìûõ ïåðåõîäîâ
// _______________________________________________________________
// Ñîáûòèå Start:               Reserved        ->  toRestaurant
// ---------------------------------------------------------------
// Ñîáûòèå ArriveAtRestaurant:  ToRestaurant    ->  AtRestaurant
// ---------------------------------------------------------------
// Ñîáûòèå PickUpOrder:         AtRestaurant    ->  ToCustomer
// ---------------------------------------------------------------
// Ñîáûòèå DeliverOrder:        ToCustomer      ->  ToBase
// ---------------------------------------------------------------
// Ñîáûòèå ArriveAtBase:        ToBase          ->  Completed
// _______________________________________________________________

inline std::optional<MissionPhase> nextMissionPhase(MissionPhase phase, MissionEvent event)
{
    struct Transition {
        MissionPhase from;
        MissionEvent event;
        MissionPhase to;
    };
    constexpr std::array<Transition, 5> transitions{{
        {MissionPhase::Reserved, MissionEvent::Start, MissionPhase::ToRestaurant},
        {MissionPhase::ToRestaurant, MissionEvent::ArriveAtRestaurant, MissionPhase::AtRestaurant},
        {MissionPhase::AtRestaurant, MissionEvent::PickUpOrder, MissionPhase::ToCustomer},
        {MissionPhase::ToCustomer, MissionEvent::DeliverOrder, MissionPhase::ToBase},
        {MissionPhase::ToBase, MissionEvent::ArriveAtBase, MissionPhase::Completed}
    }};
    for (const auto& transition : transitions) {
        if (transition.from == phase && transition.event == event) {
            return transition.to;
        }
    }
    return std::nullopt;
}

#endif
