#include "mainwindow.h"

#include <QApplication>

#include "tests/Experiments/Experiments.h"
#include "tests/Tests/tests.h"

#include <chrono>
#include <cmath>
#include <iostream>


int main(int argc, char *argv[])
{

    QApplication app(argc, argv);
    
    Tests tests;
    Experiments experiments;

    tests.testingDataBase();

    MainWindow w;
    w.show();
    return app.exec();
}
