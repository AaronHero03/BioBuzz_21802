package org.firstinspires.ftc.teamcode;

class Vehiculo {
    protected String marca;
    protected String color;
    protected double velocidad;
    protected int asientos;

    public Vehiculo(String marca, String color, double velocidad, int asientos){
        this.marca = marca;
        this.color = color;
        this.velocidad = velocidad;
        this.asientos = asientos;
    }

    public void avanzar(){
        System.out.println("Vehiculo avanzado");
    }

    public void frenar(){
        System.out.println("Vehiculo frenando");
    }

    public void estacionar(){
        System.out.println("Vehiculo estacionado");
    }
}

class Carro extends Vehiculo {
    private int puertas;

    public Carro(String marca, String color, double velocidad, int asientos, int puertas){
        super(marca, color, velocidad, asientos);
        this.puertas = puertas;
    }

    @Override
    public void avanzar(){
        System.out.println("Carro avanzado");
    }
}

class Barco extends Vehiculo {
    private int velas;

    public Barco(String marca, String color, double velocidad, int asientos, int velas){
        super(marca, color, velocidad, asientos);
        this.velas = velas;
    }

    @Override
    public void avanzar(){
        System.out.println("Barco avanzado");
    }
}

public class Practica {
    public static void main(String[] args) {
        Barco barco1 = new Barco("No se", "Blanco", 2.0, 20, 2);
        Vehiculo vehiculo = new Vehiculo("Ferrari", "Azul", 20, 1);
        Carro carro = new Carro("Toyota", "Rojo", 15.0, 4, 4);
        Carro carro2 = new Carro("Ferrari", "Rojo", 15.0, 4, 2);
    }
}
